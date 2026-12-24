#include "localization.hpp"

#include <omp.h>
#include <tf2_ros/buffer.h>
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <thread>
#include <vector>

#include "navigation.hpp"
#include "oriented_field_localization/map_yaml_loader.hpp"
#include "oriented_field_localization/oriented_field_matcher.hpp"

namespace {
namespace ofl = oriented_field_localization;
using Scan = sensor_msgs::msg::LaserScan;
using Grid = nav_msgs::msg::OccupancyGrid;
using Pose = ofl::PoseCandidate;
constexpr double pi = 3.14159265358979323846;
constexpr double maxRange = 10.0;
double wrap(double a) { return std::remainder(a, 2 * pi); }
double yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

bool freeCell(const Grid& grid, const Pose& p) {
  const auto& g = grid.info;
  const double a = yaw(g.origin.orientation);
  const double dx = p.x - g.origin.position.x, dy = p.y - g.origin.position.y;
  const double x = (std::cos(a) * dx + std::sin(a) * dy) / g.resolution;
  const double y = (std::cos(a) * dy - std::sin(a) * dx) / g.resolution;
  if (!(x >= 0 && y >= 0 && x < g.width && y < g.height)) return false;
  const auto value = grid.data[size_t(y) * g.width + size_t(x)];
  return value >= 0 && value < 65;
}

struct Job {
  std::string file;
  size_t session;
  Grid::ConstSharedPtr grid;
  std::vector<ofl::Beam> beams;
};
struct Result {
  Pose pose;
  double margin = 0, miss = 1;
  std::string error;
};

// A single background worker owns the large FFT cache and runs one frame at a
// time. Replacing a job invalidates even an in-flight result, without waiting
// for OpenCV on the Web/ROS thread. No queue of old scans can accumulate.
class Matcher {
  std::mutex mutex;
  std::condition_variable cv;
  bool quit = false;
  size_t ticket = 0;
  std::optional<Job> pending;
  std::optional<Result> result;
  std::thread worker;

  void run() {
    cv::setNumThreads(1);
    omp_set_num_threads(std::min(6, omp_get_max_threads()));
    std::unique_ptr<ofl::OrientedFieldLocalizer> engine;
    size_t loaded = 0;
    ofl::LoadedMap map;
    for (;;) {
      std::unique_lock<std::mutex> lock(mutex);
      cv.wait(lock, [&] { return quit || pending.has_value(); });
      if (quit) return;
      Job job = std::move(*pending);
      pending.reset();
      const auto current = ticket;
      lock.unlock();
      Result r;
      try {
        if (loaded != job.session || job.file.empty()) {
          engine.reset();
          map = {};
          loaded = 0;
        }
        if (!job.file.empty() && !engine) {
          map = ofl::loadMapYaml(job.file);
          ofl::MatcherParams params;
          params.max_range = maxRange;
          params.pyramid_levels = 3;
          params.margin_pixels = params.recommendedMargin();
          const double scale = map.resolution / params.match_resolution;
          const double w = map.image.cols * scale, h = map.image.rows * scale;
          const double padding = 2 * params.margin_pixels;
          if (!(w >= 8 && h >= 8 && (w + padding) * (h + padding) <= 8000000))
            throw std::runtime_error("map size unsupported");
          auto next = std::make_unique<ofl::OrientedFieldLocalizer>(params);
          next->setMap(map.image, map.resolution, map.origin_x, map.origin_y, map.origin_yaw);
          engine = std::move(next);
          loaded = job.session;
        }
        if (job.grid) {
          const auto& g = job.grid->info;
          if (int(g.width) != map.image.cols || int(g.height) != map.image.rows ||
              std::abs(g.resolution - map.resolution) > 1e-5 ||
              std::hypot(g.origin.position.x - map.origin_x, g.origin.position.y - map.origin_y) >
                  .01 ||
              std::abs(wrap(yaw(g.origin.orientation) - map.origin_yaw)) > .001) {
            r.error = "当前地图与导航地图不一致";
          } else {
            const auto candidates = engine->localize(job.beams);
            if (candidates.size() >= 2 && candidates[0].score > 0 && candidates[1].score > 0) {
              r.pose = candidates.front();
              r.margin = r.pose.score / candidates[1].score;
              r.miss = engine->wallMissFraction(r.pose, job.beams);
            }
          }
        }
      } catch (const std::exception& ex) {
        std::cerr << "OFL: " << ex.what() << std::endl;
        r.error = job.grid ? "全图搜索失败" : "地图预载失败";
      }
      lock.lock();
      if (ticket == current) result = std::move(r);
    }
  }

 public:
  Matcher() : worker([this] { run(); }) {}
  ~Matcher() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      quit = true;
    }
    cv.notify_one();
    worker.join();
  }
  void submit(Job job) {
    std::lock_guard<std::mutex> lock(mutex);
    ++ticket;
    result.reset();
    pending = std::move(job);
    cv.notify_one();
  }
  std::optional<Result> take() {
    std::lock_guard<std::mutex> lock(mutex);
    auto out = std::move(result);
    result.reset();
    return out;
  }
};

std::vector<ofl::Beam> beams(const Scan& s, tf2_ros::Buffer& tf) {
  if (s.header.frame_id.empty()) return {};
  // The Web executor also receives TF. Query the buffer without waiting.
  const tf2::TimePoint stamp{std::chrono::nanoseconds(rclcpp::Time(s.header.stamp).nanoseconds())};
  const auto t = tf.lookupTransform("base_footprint", s.header.frame_id, stamp).transform;
  const double a = yaw(t.rotation) + s.angle_min;
  std::vector<ofl::Beam> out;
  for (size_t i = 0; i < s.ranges.size(); ++i) {
    const double r = s.ranges[i], theta = a + i * double(s.angle_increment);
    if (!(r >= s.range_min && r > 0 && r < s.range_max && r < maxRange)) continue;
    const double x = t.translation.x + r * std::cos(theta),
                 y = t.translation.y + r * std::sin(theta);
    const double d = std::hypot(x, y);
    if (d > 0 && d < maxRange) out.push_back({d, std::atan2(y, x)});
  }
  return out;
}
}  // namespace

struct Localization::Impl {
  Navigation& nav;
  Matcher matcher;
  std::string file, phase = "idle", message;
  size_t session = 0;
  Clock::time_point since{}, deadline{}, lastFeedback{}, still{}, sent{};
  int64_t lastScan = 0;
  bool running = false, loading = false, working = false;
  Grid::ConstSharedPtr grid;
  std::vector<Pose> samples;
  Pose seed;
  int64_t minTransformStamp = 0;
  int attempts = 0;

  explicit Impl(Navigation& n) : nav(n) {}
  void begin() {
    nav.invalidatePose();
    running = loading = true;
    working = false;
    grid.reset();
    lastScan = 0;
    attempts = 0;
    samples.clear();
    since = Clock::now();
    deadline = {};
    phase = "preparing";
    message = "正在准备自动定位";
    matcher.submit({file, session, {}, {}});
  }
  void fail(const std::string& why) {
    running = false;
    nav.invalidatePose();
    phase = "failed";
    message = why + "，请重新定位或手动设置初始位姿";
  }
  void accept(const Result& r) {
    ++attempts;
    // Keep the upstream GLOBAL margin gate and additionally require at least
    // 55% wall support. The two tested positions had up to 39.2% misses.
    if (!(r.margin >= 1.05 && r.miss <= .45 && std::isfinite(r.pose.yaw) &&
          freeCell(*grid, r.pose)))
      samples.clear();
    else
      samples.push_back(r.pose);
    if (samples.size() == 3) {
      const auto& a = samples[0];
      const auto& b = samples[1];
      const auto& c = samples[2];
      auto median = [](double x, double y, double z) {
        return std::clamp(z, std::min(x, y), std::max(x, y));
      };
      Pose p{median(a.x, b.x, c.x), median(a.y, b.y, c.y),
             wrap(a.yaw + median(0, wrap(b.yaw - a.yaw), wrap(c.yaw - a.yaw)))};
      const bool consistent = std::all_of(samples.begin(), samples.end(), [&](const Pose& v) {
        return std::hypot(v.x - p.x, v.y - p.y) <= .10 &&
               std::abs(wrap(v.yaw - p.yaw)) <= 4 * pi / 180 + 1e-8;
      });
      if (consistent && freeCell(*grid, p)) {
        auto error = nav.setPose(p.x, p.y, p.yaw, "", true);
        if (!error.empty()) return fail(error);
        seed = p;
        phase = "confirming";
        message = "三帧一致，等待 AMCL 确认";
        return;
      }
      samples.erase(samples.begin());
    }
    if (attempts >= 6) return fail("定位可信度不足");
    message = "正在自动定位 · " + std::to_string(samples.size()) + "/3 帧";
  }
};

Localization::Localization(Navigation& n) : impl(std::make_unique<Impl>(n)) {}
Localization::~Localization() = default;
bool Localization::active() const {
  const auto& nav = impl->nav;
  if (nav.selfLocalizing()) return !nav.localized() && nav.trackingPhase() != "failed";
  return impl->running;
}
void Localization::start(const std::string& file) {
  if (impl->nav.selfLocalizing()) return;  // The selected node owns both acquisition and tracking.
  impl->file = file;
  ++impl->session;
  impl->begin();
}
void Localization::reset() {
  auto& s = *impl;
  s.file.clear();
  s.running = false;
  s.grid.reset();
  s.phase = "idle";
  s.message.clear();
  s.matcher.submit({{}, ++s.session, {}, {}});
}
std::string Localization::retry() {
  if (impl->nav.selfLocalizing()) return impl->nav.resetSearch();
  auto& s = *impl;
  if (s.file.empty() || !s.nav.ready() || s.nav.busy() || s.running || s.nav.waitingPose())
    return "请等待导航就绪、当前目标或定位结束";
  s.begin();
  return "";
}
void Localization::manual() {
  if (impl->nav.selfLocalizing()) return;
  impl->running = false;
  impl->phase = "manual";
  impl->message.clear();
}
void Localization::feedback(double v, double w) {
  auto& s = *impl;
  const auto now = Clock::now();
  if (now - s.lastFeedback > 250ms || !(std::abs(v) < .01 && std::abs(w) < .03))
    s.still = {};
  else if (s.still == Clock::time_point{})
    s.still = now;
  s.lastFeedback = now;
}
nlohmann::json Localization::state() const {
  const auto& s = *impl;
  if (s.nav.selfLocalizing()) {
    const auto phase = s.nav.trackingPhase();
    if (s.nav.usesPrism()) {
      const char* hint = s.nav.localized() ? "PRISM-Loc 持续跟踪中" :
          !s.nav.canLocate() ? "等待雷达、里程计和定位节点" :
          phase == "failed" ? "未确认位置。请重新定位或手动标出位置和朝向。" :
          phase == "manual" ? "正在处理手动位置，请保持静止" :
          phase == "lost" ? "定位更新中断，已取消目标。请检查传感器或重新定位。" :
          phase == "tracking" ? "正在同步地图坐标" :
          phase == "confirming" ? "初始位姿已发送，等待 PRISM-Loc 确认" :
          "OFL 正在全图搜索，请保持静止";
      return {{"phase", phase}, {"active", active()}, {"waiting", s.nav.waitingPose()},
              {"message", hint}};
    }
    const char* hint = phase == "predicting" ? "正从上次匹配位置按激光里程计推算，匹配恢复后自动切回。请留意位置漂移。" :
        phase == "recovering" ? "已暂停定位输出并取消目标，正在里程计预测位置附近重新匹配。请保持静止。" :
        s.nav.localized() ? "OFL 持续跟踪中" :
        !s.nav.canLocate() ? "等待雷达、里程计和定位节点" :
        phase == "failed" ? "匹配可信度不足，正在重试。可手动标出位置和朝向。" :
        phase == "manual" ? "正在验证手动位置，请保持静止" :
        phase == "lost" ? "跟踪中断，已停止导航目标。请停稳，等待重新定位。" :
        phase == "tracking" ? "正在同步地图坐标" : "OFL 全图搜索，请保持静止";
    return {{"phase", phase}, {"active", active()}, {"waiting", s.nav.waitingPose()},
            {"message", hint}};
  }
  return {{"phase", s.phase},
          {"active", s.running},
          {"waiting", s.nav.waitingPose()},
          {"message", s.message}};
}
void Localization::tick(const Grid::ConstSharedPtr& grid, const Scan::ConstSharedPtr& scan,
                        tf2_ros::Buffer& tf, int64_t nowNs) {
  auto& s = *impl;
  if (!s.running) return;
  const auto now = Clock::now();
  if (s.loading) {
    auto result = s.matcher.take();
    if (!result) {
      if (now - s.since > 25s) s.fail("预载地图超时");
      return;
    }
    if (!result->error.empty()) return s.fail(result->error);
    s.loading = false;
    s.message = "等待导航就绪后自动定位";
  }
  if (!s.nav.ready() || !grid) {
    if (s.grid) return s.fail("导航连接中断");
    return;
  }
  if (!s.grid) {
    s.grid = grid;
    s.deadline = now + 15s;
  }
  if (s.grid != grid || s.nav.busy()) return s.fail("定位期间地图或任务发生变化");
  if (now > s.deadline)
    return s.fail(s.nav.localized() ? "地图坐标未与定位结果对齐" : "自动定位超时");
  const bool stable =
      s.still != Clock::time_point{} && now - s.still >= 600ms && now - s.lastFeedback < 220ms;
  if (!stable) {
    if (s.working || s.attempts || s.phase == "confirming") return s.fail("底盘移动或反馈中断");
    s.message = "等待底盘停稳";
    return;
  }
  if (!scan) return;
  const auto stamp = rclcpp::Time(scan->header.stamp).nanoseconds();
  if (stamp > nowNs + 100000000 || stamp < nowNs - 500000000) {
    if (s.working || s.attempts) return s.fail("雷达数据过期");
    s.message = "等待最新雷达数据";
    return;
  }
  if (s.phase == "confirming") {
    if (s.nav.localized()) {
      // AMCL may acknowledge a new pose while TF still contains the old
      // map -> odom transform (published ahead by transform_tolerance).
      // Wait for a fresh, consistent transform before allowing a goal.
      s.message = "AMCL 已确认，正在同步地图坐标";
      try {
        const auto t = tf.lookupTransform("map", "base_footprint", tf2::TimePointZero);
        const auto when = rclcpp::Time(t.header.stamp).nanoseconds();
        const auto& tr = t.transform.translation;
        if (when >= s.minTransformStamp && when >= nowNs - 500000000 &&
            std::hypot(tr.x - s.seed.x, tr.y - s.seed.y) <= .15 &&
            std::abs(wrap(yaw(t.transform.rotation) - s.seed.yaw)) <= 8*pi/180) {
          s.running = false;
          s.phase = "success";
          s.message = "自动定位成功";
        }
      } catch (const tf2::TransformException&) {
        // Wait until the next executor iteration, bounded by deadline.
      }
    } else if (!s.nav.waitingPose()) {
      s.fail("AMCL 未确认位置");
    }
    return;
  }
  if (s.working) {
    auto result = s.matcher.take();
    if (now - s.sent > 4s) return s.fail("单帧定位超时");
    if (!result) return;
    s.working = false;
    if (!result->error.empty()) return s.fail(result->error);
    s.accept(*result);
    if (s.phase == "confirming") s.minTransformStamp = nowNs;
    return;
  }
  if (stamp <= s.lastScan) return;
  s.lastScan = stamp;
  try {
    auto points = beams(*scan, tf);
    if (points.size() < 80) {
      s.samples.clear();
      s.message = "有效雷达点不足，请检查遮挡";
      return;
    }
    s.matcher.submit({s.file, s.session, grid, std::move(points)});
    s.sent = now;
    s.working = true;
    s.phase = "matching";
    s.message = "正在自动定位 · " + std::to_string(s.samples.size()) + "/3 帧";
  } catch (const tf2::TransformException&) {
    s.samples.clear();
    s.message = "等待雷达坐标变换";
  }
}
