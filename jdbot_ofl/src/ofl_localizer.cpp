// The scan, the map pose and the odometry used for a correction must refer to
// the same instant. The odometry node remains the sole owner of odom -> base.
#include <omp.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>

#include "oriented_field_localization/oriented_field_matcher.hpp"

namespace {
using namespace std::chrono_literals;
namespace ofl = oriented_field_localization;
using Pose = ofl::PoseCandidate;
using Grid = nav_msgs::msg::OccupancyGrid;
using Scan = sensor_msgs::msg::LaserScan;
using Initial = geometry_msgs::msg::PoseWithCovarianceStamped;
using Fix = geometry_msgs::msg::PoseStamped;
using Status = std_msgs::msg::String;
using Reset = std_srvs::srv::Empty;
using Clock = std::chrono::steady_clock;
constexpr double rad = 3.14159265358979323846 / 180;
double wrap(double a) { return std::remainder(a, 360 * rad); }
double yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
geometry_msgs::msg::Quaternion rotation(double a) {
  geometry_msgs::msg::Quaternion q;
  q.w = std::cos(a / 2);
  q.z = std::sin(a / 2);
  return q;
}
Pose compose(const Pose& a, const Pose& b) {
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw)};
}
Pose inverse(const Pose& p) { return compose({0, 0, -p.yaw}, {-p.x, -p.y, 0}); }
bool near(const Pose& a, const Pose& b, double distance, double angle) {
  return std::hypot(a.x - b.x, a.y - b.y) <= distance && std::abs(wrap(a.yaw - b.yaw)) <= angle;
}
Pose interpolate(const Pose& a, const Pose& b, double gain) {
  return {a.x + gain * (b.x - a.x), a.y + gain * (b.y - a.y),
          wrap(a.yaw + gain * wrap(b.yaw - a.yaw))};
}

class Localizer : public rclcpp::Node {
  tf2_ros::Buffer buffer{get_clock()};
  tf2_ros::TransformListener listener{buffer};
  tf2_ros::TransformBroadcaster broadcaster{*this};
  rclcpp::Publisher<Fix>::SharedPtr fixes;
  rclcpp::Publisher<Status>::SharedPtr states;
  rclcpp::Subscription<Grid>::SharedPtr maps;
  rclcpp::Subscription<Scan>::SharedPtr scans;
  rclcpp::Subscription<Initial>::SharedPtr seeds;
  rclcpp::Service<Reset>::SharedPtr reset;
  rclcpp::TimerBase::SharedPtr watchdog;
  Grid::ConstSharedPtr grid;
  std::unique_ptr<ofl::OrientedFieldLocalizer> engine;
  // Keep the last accepted map -> odom correction across scan-to-map misses.
  // A sensor fault invalidates the output and leaves only a recovery prior.
  std::optional<Pose> mapOdom, manual, recovery;
  Pose lastOdom;
  double distance = 0, turn = 0;
  int64_t odomStamp = 0;
  Clock::time_point lastMatch{}, recoveryStart{};
  Pose previousOdom, firstGuess;
  std::string phase = "searching";
  int consistent = 0, attempts = 0;
  int64_t lastScan = 0;
  Clock::time_point lastOutput{}, nextSearch{};

  void state(const std::string& value) {
    if (phase != value) RCLCPP_INFO(get_logger(), "OFL %s", value.c_str());
    phase = value;
    Status message;
    message.data = phase;
    states->publish(message);
  }

  void restart(const std::string& reason) {
    mapOdom.reset();
    manual.reset();
    recovery.reset();
    consistent = attempts = 0;
    distance = turn = 0;
    nextSearch = {};
    state(reason);
  }

  void load(Grid::ConstSharedPtr msg) {
    restart("searching");
    grid.reset();
    engine.reset();
    const auto& g = msg->info;
    try {
      ofl::MatcherParams params;
      params.margin_pixels = params.recommendedMargin();
      params.track_search_m = .55;
      params.track_angle_window_deg = 24;
      const double scale = g.resolution / params.match_resolution, pad = 2 * params.margin_pixels;
      if (msg->header.frame_id != "map" || !g.width || !g.height ||
          msg->data.size() != size_t(g.width) * g.height || msg->data.size() > 16000000 ||
          !(g.width * scale >= 8 && g.height * scale >= 8 &&
            (g.width * scale + pad) * (g.height * scale + pad) <= 8000000))
        throw std::runtime_error("invalid or oversized grid");
      cv::Mat image(g.height, g.width, CV_8UC1);
      for (size_t i = 0; i < msg->data.size(); ++i) {
        int v = msg->data[i];
        image.at<uint8_t>(g.height - 1 - i / g.width, i % g.width) = v < 0     ? 205
                                                                     : v >= 65 ? 0
                                                                               : 254;
      }
      auto next = std::make_unique<ofl::OrientedFieldLocalizer>(params);
      next->setMap(image, g.resolution, g.origin.position.x, g.origin.position.y,
                   yaw(g.origin.orientation));
      engine = std::move(next);
      grid = msg;
    } catch (const std::exception& e) {
      state("failed");
      RCLCPP_ERROR(get_logger(), "OFL map: %s", e.what());
    }
  }

  bool freeCell(const Pose& p) const {
    const auto& g = grid->info;
    const auto local =
        compose(inverse({g.origin.position.x, g.origin.position.y, yaw(g.origin.orientation)}), p);
    const double x = local.x / g.resolution, y = local.y / g.resolution;
    if (!(x >= 0 && x < g.width && y >= 0 && y < g.height && std::isfinite(p.yaw))) return false;
    const auto v = grid->data[size_t(y) * g.width + size_t(x)];
    return v >= 0 && v < 65;
  }

  Pose lookup(const std::string& parent, const std::string& child, const rclcpp::Time& at) {
    const auto t =
        buffer.lookupTransform(parent, child, at, rclcpp::Duration::from_seconds(.12)).transform;
    return {t.translation.x, t.translation.y, yaw(t.rotation)};
  }

  double elapsed() const { return std::chrono::duration<double>(Clock::now() - lastMatch).count(); }

  void stopTracking(const char* reason, bool keepPrior = true) {
    RCLCPP_WARN(get_logger(), "OFL stopped: %s (%.2fs, %.2fm, %.1f deg since match)", reason,
                elapsed(), distance, turn / rad);
    const auto prior = mapOdom;
    restart(keepPrior ? "recovering" : "lost");
    if (keepPrior) {
      recovery = prior;
      recoveryStart = Clock::now();
    }
  }

  // A missing scan/TF must never be treated as a usable odometry prediction.
  void rejectInput(const char* reason) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "OFL rejected input: %s", reason);
    consistent = 0;
    if (mapOdom || recovery) return;
    if (++attempts >= 6) {
      manual.reset();
      state("failed");
      nextSearch = Clock::now() + 1s;
    }
  }

  void predict(const Pose& prior, const rclcpp::Time& stamp) {
    if (!freeCell(prior)) return stopTracking("prediction outside free space");
    state("predicting");
    publish(prior, stamp);
  }

  void publish(const Pose& base, const rclcpp::Time& stamp) {
    // Keep the correction available between scans, without extrapolating odometry.
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.header.stamp = stamp + rclcpp::Duration::from_seconds(.4);
    tf.transform.translation.x = mapOdom->x;
    tf.transform.translation.y = mapOdom->y;
    tf.transform.rotation = rotation(mapOdom->yaw);
    broadcaster.sendTransform(tf);
    Fix msg;
    msg.header.frame_id = "map";
    msg.header.stamp = stamp;
    msg.pose.position.x = base.x;
    msg.pose.position.y = base.y;
    msg.pose.orientation = rotation(base.yaw);
    fixes->publish(msg);
    lastOutput = Clock::now();
  }

  void match(const Scan& scan) {
    if (!engine || Clock::now() < nextSearch) return;
    const rclcpp::Time start(scan.header.stamp);
    if (start.nanoseconds() <= lastScan || scan.ranges.empty()) return;
    lastScan = start.nanoseconds();
    const double span = (scan.ranges.size() - 1) * double(scan.time_increment);
    if (!(span >= 0 && span < .5) || scan.header.frame_id.empty())
      return rejectInput("scan timing/frame");
    const auto stamp = start + rclcpp::Duration::from_seconds(span * .5);
    const auto age = (now() - stamp).seconds();
    if (!(age >= -.1 && age <= .5)) return rejectInput("stale scan");
    const Pose sensor = lookup("base_footprint", scan.header.frame_id, stamp);
    const Pose odom = lookup("odom", "base_footprint", stamp);
    std::vector<ofl::Beam> points;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      double r = scan.ranges[i], a = sensor.yaw + scan.angle_min + i * double(scan.angle_increment);
      if (!(r >= scan.range_min && r > 0 && r < scan.range_max && r < 10)) continue;
      const double x = sensor.x + r * std::cos(a), y = sensor.y + r * std::sin(a);
      const double d = std::hypot(x, y);
      if (d > 0 && d < 10) points.push_back({d, std::atan2(y, x)});
    }
    if (points.size() < 80) return rejectInput("fewer than 80 usable beams");
    if (mapOdom) {
      const double dt = (stamp.nanoseconds() - odomStamp) * 1e-9;
      if (dt <= 0) return rejectInput("non-monotonic scan midpoint");
      const double step = std::hypot(odom.x - lastOdom.x, odom.y - lastOdom.y);
      const double angle = std::abs(wrap(odom.yaw - lastOdom.yaw));
      // The K3's speed limits are well below these discontinuity thresholds.
      if (!(step <= .08 + dt && angle <= 5 * rad + 3.2 * dt))
        return stopTracking("odometry jump", false);
      distance += step;
      turn += angle;
      if (dt > .8 || Clock::now() - lastOutput > 800ms) return stopTracking("sensor gap");
    }
    lastOdom = odom;
    odomStamp = stamp.nanoseconds();
    if (recovery && Clock::now() - recoveryStart >= 6s) {
      RCLCPP_WARN(get_logger(), "OFL local recovery timed out, starting global search");
      restart("searching");
    }
    const bool local = mapOdom || recovery || manual;
    const auto prior = mapOdom    ? compose(*mapOdom, odom)
                       : recovery ? compose(*recovery, odom)
                                  : manual.value_or(Pose{});
    const auto candidates = local ? engine->track(points, prior) : engine->localize(points);
    if ((now() - stamp).seconds() > .5) return rejectInput("scan expired during matching");
    const Pose best = candidates.empty() ? Pose{} : candidates.front();
    const double miss = best.score > 0 ? engine->wallMissFraction(best, points) : 1.;
    const double second = candidates.size() > 1 ? candidates[1].score : 0.;
    const char* reason = nullptr;
    if (!(best.score > 0))
      reason = "no candidate";
    else if (!local && !(second > 0 && best.score >= 1.05 * second))
      reason = "ambiguous";
    else if (!freeCell(best))
      reason = "occupied or unknown";
    else if (!(miss <= .45))
      reason = "wall mismatch";
    else if (local && !near(best, prior, mapOdom ? .30 : .50, (mapOdom ? 12 : 24) * rad))
      reason = "correction too large";
    if (reason) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "OFL %s: %s, beams=%zu score=%.3f second=%.3f miss=%.2f delta=%.2fm/%.1fdeg",
          phase.c_str(), reason, points.size(), best.score, second, miss,
          std::hypot(best.x - prior.x, best.y - prior.y), wrap(best.yaw - prior.yaw) / rad);
      consistent = 0;
      if (mapOdom) return predict(prior, stamp);
      return rejectInput(reason);
    }

    if (!mapOdom) {
      // Confirm at rest after startup, a manual seed or a stopped recovery.
      if (!consistent || !near(firstGuess, best, .10, 4 * rad) ||
          !near(previousOdom, odom, .04, 3 * rad)) {
        consistent = 0;
        firstGuess = best;
        previousOdom = odom;
      }
      if (++consistent < 3) {
        state(recovery ? "recovering" : manual ? "manual" : "searching");
        return;
      }
    } else if (phase == "predicting") {
      // Compare at the same odometry pose so motion between scans does not
      // prevent reacquisition. Never apply an isolated match to the map TF.
      const auto correction = compose(best, inverse(odom));
      if (!consistent || !near(compose(firstGuess, odom), best, .10, 4 * rad)) {
        firstGuess = correction;
        consistent = 1;
        return predict(prior, stamp);
      }
    }
    const Pose corrected = mapOdom ? interpolate(prior, best, .35) : best;
    if (!freeCell(corrected)) {
      consistent = 0;
      return predict(prior, stamp);
    }
    if (phase == "predicting")
      RCLCPP_INFO(get_logger(), "OFL map match restored after %.2fs, %.2fm, %.1f deg",
                  elapsed(), distance, turn / rad);
    mapOdom = compose(corrected, inverse(odom));
    recovery.reset();
    manual.reset();
    consistent = attempts = 0;
    distance = turn = 0;
    lastMatch = Clock::now();
    state("tracking");
    publish(corrected, stamp);
  }

 public:
  Localizer() : Node("ofl") {
    RCLCPP_INFO(get_logger(), "OFL continuous odometry fallback enabled");
    fixes = create_publisher<Fix>("ofl/pose", 1);
    states = create_publisher<Status>("ofl/status", 1);
    maps = create_subscription<Grid>("map", rclcpp::QoS(1).transient_local(),
                                     [this](Grid::ConstSharedPtr m) { load(m); });
    seeds = create_subscription<Initial>("initialpose", 1, [this](Initial::ConstSharedPtr m) {
      if (!grid || m->header.frame_id != "map") return;
      const auto& p = m->pose.pose;
      const Pose seed{p.position.x, p.position.y, yaw(p.orientation)};
      if (!freeCell(seed)) return;
      restart("manual");
      manual = seed;
    });
    reset =
        create_service<Reset>("ofl/global_localization",
                              [this](const std::shared_ptr<Reset::Request>,
                                     std::shared_ptr<Reset::Response>) { restart("searching"); });
    scans = create_subscription<Scan>(
        "scan", rclcpp::SensorDataQoS().keep_last(1), [this](Scan::ConstSharedPtr m) {
          try {
            match(*m);
          } catch (const tf2::TransformException& e) {
            consistent = 0;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "OFL TF: %s", e.what());
          } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "OFL: %s", e.what());
            rejectInput("matcher exception");
          }
        });
    watchdog = create_wall_timer(100ms, [this] {
      if (mapOdom && Clock::now() - lastOutput > 800ms)
        stopTracking("scan or TF timeout");
    });
  }
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  cv::setNumThreads(1);
  omp_set_num_threads(std::min(6, omp_get_max_threads()));
  rclcpp::spin(std::make_shared<Localizer>());
  rclcpp::shutdown();
}
