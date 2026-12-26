#include <png.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <geometry_msgs/msg/twist.hpp>
#include <iostream>
#include <map>
#include <mutex>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <thread>
#include <utility>
#include <vector>

#include "http.hpp"
#include "localization.hpp"
#include "map_library.hpp"
#include "navigation.hpp"
#include "network.hpp"
#include "process.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;
using Twist = geometry_msgs::msg::Twist;
using Grid = nav_msgs::msg::OccupancyGrid;
using Scan = sensor_msgs::msg::LaserScan;
using Odom = nav_msgs::msg::Odometry;

namespace {
const std::map<std::string, std::vector<std::string>> mappingLaunches = {
    {"lidar", {"cartographer.launch.py"}},
    {"fused", {"cartographer_wheel_odom.launch.py"}},
    {"fused_loop", {"cartographer_wheel_odom.launch.py", "loop_closure:=true"}},
    {"fused_toolbox", {"cartographer_slam_toolbox.launch.py"}},
};

volatile std::sig_atomic_t quitting = 0;
void interrupt(int) { quitting = 1; }
int64_t millis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch())
      .count();
}
double yaw(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
Reply error(const std::string& text) { return {409, json{{"error", text}}.dump()}; }
std::string readFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot open " + path.string());
  return std::string(std::istreambuf_iterator<char>(in), {});
}

// ROS grid rows start at the lower left. Flip once for the browser's image coordinates.
std::string render(const Grid& grid) {
  png_image img{};
  img.version = PNG_IMAGE_VERSION;
  img.format = PNG_FORMAT_RGBA;
  img.width = grid.info.width;
  img.height = grid.info.height;
  std::vector<unsigned char> rgba;
  rgba.reserve(grid.data.size() * 4);
  for (unsigned y = img.height; y; --y) {
    for (unsigned x = 0; x < img.width; ++x) {
      int v = grid.data[(y - 1) * img.width + x];
      if (v < 0)
        rgba.insert(rgba.end(), {0, 0, 0, 0});
      else {
        auto c = static_cast<unsigned char>(std::clamp(253 - v * 3, 15, 241));
        rgba.insert(rgba.end(), {c, static_cast<unsigned char>(c + 7),
                                 static_cast<unsigned char>(c + 10), 255});
      }
    }
  }
  png_alloc_size_t n = 0;
  if (!png_image_write_to_memory(&img, nullptr, &n, 0, rgba.data(), 0, nullptr)) return {};
  std::string png(n, 0);
  if (!png_image_write_to_memory(&img, png.data(), &n, 0, rgba.data(), 0, nullptr)) return {};
  png.resize(n);
  return png;
}

// Only the worker touches the encoder. Keep at most one waiting grid and
// publish each PNG with the exact grid (origin, resolution, cells) it used.
class MapRenderer {
 public:
  struct Frame {
    Grid::ConstSharedPtr map;
    Clock::time_point received;
    std::string image;
  };

  MapRenderer() : worker([this] { run(); }) {}
  ~MapRenderer() {
    {
      std::lock_guard lock(mutex);
      closing = true;
    }
    ready.notify_one();
    worker.join();
  }

  void submit(Grid::ConstSharedPtr map) {
    {
      std::lock_guard lock(mutex);
      pending = {std::move(map), Clock::now(), {}};
    }
    ready.notify_one();
  }

  Frame take() {
    std::lock_guard lock(mutex);
    return std::exchange(completed, Frame{});
  }

  void reset() {
    std::lock_guard lock(mutex);
    ++session;  // Discard in-flight work even if the next session has started.
    pending = {};
    completed = {};
  }

 private:
  void run() {
    std::unique_lock lock(mutex);
    while (true) {
      ready.wait(lock, [this] { return closing || pending.map; });
      if (closing) return;
      const auto current = session;
      auto frame = std::exchange(pending, Frame{});
      lock.unlock();
      try {
        frame.image = render(*frame.map);
      } catch (const std::exception& e) {
        std::cerr << "Map rendering failed: " << e.what() << std::endl;
      }
      lock.lock();
      if (current == session && !frame.image.empty()) completed = std::move(frame);
    }
  }

  std::mutex mutex;
  std::condition_variable ready;
  Frame pending, completed;
  unsigned session = 0;
  bool closing = false;
  std::thread worker;
};

class Robot {
  struct SpeedRange {
    double min, initial, max, step;
    bool accepts(double value) const { return value >= min && value <= max; }
    json settings() const {
      return {{"min", min}, {"initial", initial}, {"max", max}, {"step", step}};
    }
  };
  static constexpr SpeedRange linear{0.01, 0.25, 0.50, 0.01};
  static constexpr SpeedRange angular{0.05, 0.50, 1.50, 0.05};
  // Keep the manual watchdog below the chassis' independent 400 ms timeout.
  static constexpr int64_t driveTimeoutMs = 380;
  static constexpr int64_t maxStateAgeMs = 600;
  static constexpr int64_t maxDriveFromStampMs = 650;

  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("jdbot_web");
  rclcpp::executors::SingleThreadedExecutor executor;
  tf2_ros::Buffer tf{node->get_clock()};
  tf2_ros::TransformListener listener{tf, node, false};
  rclcpp::Publisher<Twist>::SharedPtr velocity = node->create_publisher<Twist>("/cmd_vel", 1);
  rclcpp::Subscription<Odom>::SharedPtr odomSub;
  rclcpp::Subscription<Grid>::SharedPtr mapSub;
  rclcpp::Subscription<Scan>::SharedPtr scanSub;

  Process chassis, lidar, slam, saver;
  Navigation nav{node};
  Localization localization{nav};
  Network network;
  Clock::time_point nextBrake{};
  MapRenderer renderer;
  Grid::ConstSharedPtr navGrid;
  fs::path maps;
  std::string issue, saved, saving, png;
  std::map<std::string, Reply, std::less<>> assets;
  Clock::time_point started{}, lastScan{}, lastValidScan{}, lastMap{}, lastOdom{}, saveStart{};
  json grid = nullptr;
  Scan::ConstSharedPtr scan;
  double v = 0, w = 0;
  int revision = 0;
  bool mapping = false;
  std::string mappingMode = "lidar";
  int64_t driveUntil = 0, barrier = 0, lastSeq = 0;
  std::string driver;

  bool online() const {
    return chassis.active() && Clock::now() - lastOdom < 750ms &&
           velocity->get_subscription_count() > 0;
  }
  bool scanning() const { return (mapping || nav.enabled()) && Clock::now() - lastScan < 1500ms; }
  bool ready() const {
    return mapping && scanning() && !png.empty() && Clock::now() - lastMap < 4s;
  }

  void brake() {
    velocity->publish(Twist{});
    barrier = millis();
    driveUntil = 0;
    driver.clear();
  }

  Reply drive(const json& message) {
    int x = message.at("x").get<int>(), z = message.at("z").get<int>();
    if (x == 0 && z == 0) {
      // 松键、失焦和遥控掉线只释放手动控制。显式停车始终可以取消导航。
      if (message.value("manual", false)) {
        if (nav.busy() || (!driver.empty() && driver != message.value("id", "")))
          return {200, "{}"};
      } else {
        nav.cancel("用户主动停车");
      }
      brake();
      return {200, "{}"};
    }
    if (network.busy()) return error("切换网络期间禁止移动");
    if (localization.active() || nav.waitingPose()) return error("定位期间请保持静止");
    if (nav.busy() || nav.stopping()) return error("请先取消导航目标");
    const double speed = message.value("linear", linear.initial);
    const double turn = message.value("angular", angular.initial);
    if (!linear.accepts(speed) || !angular.accepts(turn)) return error("速度超出允许范围");
    auto stamp = message.at("stamp").get<int64_t>();
    auto seq = message.at("seq").get<int64_t>();
    auto id = message.at("id").get<std::string>();
    const auto now = millis();
    // The timestamp is echoed from /state. Delayed requests must never restart a stopped car.
    if (!online()) return error("底盘离线，请松开方向键检查连接");
    if (id.empty() || x < -1 || x > 1 || z < -1 || z > 1) return error("控制参数无效");
    if (stamp <= barrier) return error("已停车，旧指令已丢弃，请松开方向键重试");
    if (stamp > now || now - stamp > maxStateAgeMs)
      return error("页面状态超时，请松开方向键检查连接");
    if (!driver.empty() && driver != id) return error("其他页面正在控制底盘");
    if (!driver.empty() && seq <= lastSeq) return error("控制指令重复或乱序");
    driver = id;
    lastSeq = seq;
    driveUntil = std::min(now + driveTimeoutMs, stamp + maxDriveFromStampMs);
    Twist cmd;
    cmd.linear.x = x * speed;
    cmd.angular.z = z * turn;
    velocity->publish(cmd);
    return {200, "{}"};
  }

  void stopSession(const std::string& reason) {
    brake();
    renderer.reset();
    localization.reset();
    nav.shutdown(reason.empty() ? "用户停止导航服务" : reason);
    navGrid.reset();
    mapping = false;
    issue = reason;
    slam.stop();
    lidar.stop();
    scan.reset();
  }

  static constexpr const char* defaultLocalization = "ofl";

  Reply begin(const std::string& odomMode, const std::string& key = "",
              const std::string& params = "", const std::string& method = defaultLocalization,
              bool composition = true) {
    if (mapping || nav.enabled() || nav.stopping() || lidar.active() || slam.active() ||
        saver.active())
      return error("请先停止当前的建图或导航任务");
    if (!online()) return error("底盘未就绪，请检查 /odom_base 和 /cmd_vel");
    if (key.empty()) {
      if (!mappingLaunches.count(odomMode)) return error("建图模式无效");
      mappingMode = odomMode;
    } else {
      auto reason = nav.select(maps, key, params, method, composition, odomMode);
      if (!reason.empty()) return error(reason);
    }
    brake();
    if (!lidar.start({"ros2", "launch", "jdbot_base_bringup", "start_ydlidar.launch.py"})) {
      nav.shutdown();
      return error("无法启动雷达");
    }
    issue.clear();
    grid = nullptr;
    png.clear();
    scan.reset();
    lastScan = lastValidScan = lastMap = {};
    started = Clock::now();
    mapping = key.empty();
    if (!mapping) localization.start(nav.mapFile());
    return {200, "{}"};
  }

  Reply save(const std::string& name) {
    if (!ready() || saver.active()) return error("请等待实时地图就绪或上次保存完成");
    if (auto reason = library::checkName(name); !reason.empty()) return error(reason);
    for (auto ext : {".pgm", ".yaml"}) {
      if (fs::symlink_status(name + ext).type() != fs::file_type::not_found)
        return error("同名地图已存在，请换一个名字");
    }
    if (!saver.start({"ros2", "run", "nav2_map_server", "map_saver_cli", "-f", name, "--ros-args",
                      "-p", "save_map_timeout:=10.0"}))
      return error("无法启动 Nav2 地图保存程序");
    saving = name;
    saveStart = Clock::now();
    issue.clear();
    return {200, "{}"};
  }

  void updateMap() {
    auto frame = renderer.take();
    if (!frame.map) return;
    const auto& i = frame.map->info;
    grid = {{"rev", ++revision},
            {"width", i.width},
            {"height", i.height},
            {"res", i.resolution},
            {"x", i.origin.position.x},
            {"y", i.origin.position.y},
            {"yaw", yaw(i.origin.orientation)}};
    png = std::move(frame.image);
    if (nav.hasServer()) navGrid = std::move(frame.map);
    lastMap = frame.received;
  }

  void supervise() {
    const auto now = Clock::now();
    if (network.busy()) {
      network.tick(online());
      if (!network.busy() || now >= nextBrake) {
        brake();
        nextBrake = now + 80ms;
      }
    }
    if (driveUntil && (millis() >= driveUntil || !online())) brake();
    updateMap();
    if (chassis.poll()) {
      brake();
      stopSession("底盘进程已退出，请检查日志并重启服务");
    }
    bool lidarDone = lidar.poll(), slamDone = slam.poll();
    const auto robot = nav.busy() || nav.selfLocalizing() ? pose("base_footprint") : json(nullptr);
    // OFL 的定位超时早于雷达超时。仅在已有停车条件时用最近扫描区分原因。
    auto reason = nav.tick(scanning(), online(), !!navGrid, robot,
                           lidarDone || now - lastValidScan >= 700ms);
    if (nav.enabled()) {
      if (lidarDone || now - std::max(started, lastScan) > 30s)
        stopSession("导航雷达已退出或数据超时");
      else if (!reason.empty())
        stopSession(reason);
      else
        localization.tick(navGrid, scan, tf, node->now().nanoseconds());
    }
    if (mapping) {
      if (lidarDone || slamDone)
        stopSession("雷达或建图进程已退出，请检查日志");
      else if (now - std::max(started, lastScan) > 30s)
        stopSession("雷达数据超时，请检查 /dev/ttyUSB0");
      else if (scanning() && !slam.active()) {
        std::vector<std::string> args = {"ros2", "launch", "jdbot_slam"};
        const auto& launch = mappingLaunches.at(mappingMode);
        args.insert(args.end(), launch.begin(), launch.end());
        if (!slam.start(std::move(args)))
          stopSession("无法启动建图服务");
        else
          started = now;
      } else if (slam.active() && now - std::max(started, lastMap) > 45s) {
        stopSession("地图数据超时，请检查建图节点和 TF");
      }
    }
    if (saver.poll()) {
      auto exists = [](const std::string& p) {
        std::error_code ec;
        return fs::is_regular_file(p, ec) && fs::file_size(p, ec) > 0 && !ec;
      };
      if (saver.success && exists(saving + ".yaml") && exists(saving + ".pgm"))
        saved = (maps / (saving + ".yaml")).string();
      else
        issue = "地图保存失败，请检查服务日志和磁盘空间";
      saving.clear();
    }
    if (saver.active() && now - saveStart > 30s) saver.stop();
  }

  json pose(const std::string& frame) {
    try {
      auto t = tf.lookupTransform("map", frame, tf2::TimePointZero);
      if ((node->now() - rclcpp::Time(t.header.stamp)).seconds() > 1.5) return nullptr;
      return {t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation)};
    } catch (const tf2::TransformException&) {
      return nullptr;
    }
  }

  Reply state() {
    json points = json::array(), robot = nullptr;
    if (scanning() && scan && (slam.active() || nav.hasServer())) {
      robot = pose("base_footprint");
      auto laser = pose(scan->header.frame_id);
      if (!laser.is_null()) {
        double x = laser[0], y = laser[1], angle = laser[2];
        for (size_t i = 0; i < scan->ranges.size(); ++i) {
          double r = scan->ranges[i];
          if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max || r <= 0) continue;
          double a = angle + scan->angle_min + i * scan->angle_increment;
          points.push_back(std::round((x + r * std::cos(a)) * 100) / 100);
          points.push_back(std::round((y + r * std::sin(a)) * 100) / 100);
        }
      }
    }
    auto navigation = nav.state();
    navigation["localization"] = localization.state();
    json s = {{"stamp", millis()},
              {"online", online()},
              {"switching", network.busy()},
              {"limits", {{"linear", linear.settings()}, {"angular", angular.settings()}}},
              {"v", v},
              {"w", w},
              {"mapping", mapping},
              {"mapping_mode", mappingMode},
              {"stopping", lidar.stopping() || slam.stopping() || nav.stopping()},
              {"nav", std::move(navigation)},
              {"scan", scanning()},
              {"slam", slam.active()},
              {"ready", ready()},
              {"pose", robot},
              {"points", points},
              {"grid", grid},
              {"issue", issue},
              {"saved", saved},
              {"saving", saving}};
    return {200, s.dump()};
  }

  Reply locate(const json& msg, bool goal) {
    if (!navGrid || msg.at("rev").get<int>() != revision || !scanning() || !online() || driveUntil)
      return error("请停车并等待当前地图和传感器就绪");
    const double x = msg.at("x"), y = msg.at("y"), angle = msg.at("yaw");
    const auto& g = navGrid->info;
    const double a = yaw(g.origin.orientation), dx = x - g.origin.position.x,
                 dy = y - g.origin.position.y;
    const double col = (dx * std::cos(a) + dy * std::sin(a)) / g.resolution;
    const double row = (dy * std::cos(a) - dx * std::sin(a)) / g.resolution;
    if (!(col >= 0 && col < g.width && row >= 0 && row < g.height && std::abs(angle) <= 3.142))
      return error("所选位置超出地图范围");
    const int cell = navGrid->data[size_t(row) * g.width + size_t(col)];
    if (cell < 0 || cell >= 65) return error("请在已知的空闲区域选点");
    std::string owner;
    if (goal) {
      owner = msg.at("id").get<std::string>();
      auto stamp = msg.at("stamp").get<int64_t>();
      auto now = millis();
      if (owner.empty() || stamp <= barrier || stamp > now || now - stamp > 1000 ||
          pose("base_footprint").is_null())
        return error("定位或页面数据已失效，请重新确认");
    }
    if (goal && localization.active()) return error("请等待定位完成");
    auto reason = nav.setPose(x, y, angle, owner);
    if (!goal && reason.empty()) localization.manual();
    if (!reason.empty()) return error(reason);
    return {200, "{}"};
  }

  Reply route(std::string_view path, std::string_view body, bool post) {
    if (!post) {
      auto it = assets.find(path);
      if (it != assets.end()) return it->second;
      if (path == "/maps" || path.substr(0, 6) == "/maps/") {
        if (path != "/maps" && (driveUntil || nav.busy())) return error("请先停车");
        return library::get(maps, path);
      }
      if (path == "/state") return state();
      if (path == "/network") return {200, network.status().dump()};
      if (path == "/map.png" && !png.empty()) return {200, png, "image/png"};
    } else {
      auto message = json::parse(body);
      if (path == "/drive") return drive(message);
      if (network.busy() && path != "/nav/cancel" && path != "/stop")
        return error("正在切换网络，请稍候");
      if (path == "/network") {
        if (mapping || nav.enabled() || nav.stopping() || lidar.active() || slam.active() ||
            saver.active())
          return error("请先停止建图和导航，等待保存完成");
        if (!online()) return error("请先检查底盘连接");
        const auto stamp = message.at("stamp").get<int64_t>();
        if (stamp <= 0 || stamp > millis() || millis() - stamp > 1200)
          return error("连接已过期，请重试");
        if (!network.start(message.at("packet").get<std::string>()))
          return error("网络管理服务不可用");
        brake();
        return {200, "{}"};
      }
      if (path == "/start") return begin(message.value("mapping_mode", "lidar"));
      if (path == "/nav/start") {
        const auto key = message.at("map").get<std::string>();
        if (key.empty()) return error("请选择地图");
        // 旧版网页用布尔开关选择轮式辅助或纯激光。
        const std::string odomMode = message.contains("odom_mode")
            ? message.at("odom_mode").get<std::string>()
            : (message.value("use_wheel_odom", true) ? Navigation::defaultOdomMode : "lidar");
        return begin(odomMode, key, message.value("params", Navigation::defaultParams),
                     message.value("localization", std::string(defaultLocalization)),
                     message.value("use_composition", true));
      }
      if (path == "/nav/relocalize") {
        const auto stamp = message.at("stamp").get<int64_t>();
        if (!navGrid || !nav.enabled() || !online() || !scanning() || driveUntil ||
            stamp <= barrier || stamp > millis() || millis() - stamp > 1200 ||
            message.at("rev").get<int>() != revision)
          return error("请停车并等待当前地图和传感器就绪");
        const auto reason = localization.retry();
        if (!reason.empty()) return error(reason);
        brake();
        return {200, "{}"};
      }
      if (path == "/nav/initial" || path == "/nav/goal")
        return locate(message, path == "/nav/goal");
      if (path == "/nav/pulse") {
        const bool accepted = nav.heartbeat(message.at("id").get<std::string>(),
                                            message.at("stamp").get<int64_t>());
        return {200, json{{"accepted", accepted}}.dump()};
      }
      if (path == "/nav/cancel") {
        nav.cancel("用户取消目标");
        brake();
        return {200, "{}"};
      }
      if (path == "/nav/stop") {
        if (!nav.enabled()) return error("导航尚未启动");
        stopSession("");
        return {200, "{}"};
      }
      if (path == "/stop") {
        if (nav.enabled()) return error("请从导航面板停止导航");
        if (saver.active()) return error("请等待地图保存完成");
        stopSession("");
        return {200, "{}"};
      }
      if (path == "/maps/rename" || path == "/maps/trash" || path == "/maps/restore") {
        if (driveUntil || nav.enabled() || nav.stopping() || saver.active())
          return error("请先停车、退出导航并等待保存完成");
        return library::change(maps, path, message.at("key").get<std::string>(),
                               message.value("name", ""), saved);
      }
      if (path == "/save") return save(message.at("name").get<std::string>());
    }
    return {404, "{}"};
  }

 public:
  Robot() {
    fs::path dir = ament_index_cpp::get_package_share_directory("jdbot_web") + "/static";
    assets["/"] = {200, readFile(dir / "index.html"), "text/html; charset=utf-8"};
    assets["/app.js"] = {200, readFile(dir / "app.js"), "application/javascript"};
    assets["/maps.js"] = {200, readFile(dir / "maps.js"), "application/javascript"};
    for (const auto* file : {"network.js", "nacl-fast.min.js"})
      assets[std::string("/") + file] = {200, readFile(dir / file), "application/javascript"};
    assets["/style.css"] = {200, readFile(dir / "style.css"), "text/css"};
    maps = fs::absolute(setting("JDBOT_MAPS", setting("HOME", ".") + "/jdbot_ws/maps"));
    fs::create_directories(maps);
    fs::current_path(maps);  // map_saver_cli writes a portable relative image filename.
    odomSub = node->create_subscription<Odom>("/odom_base", rclcpp::SensorDataQoS(),
                                              [this](Odom::ConstSharedPtr msg) {
                                                lastOdom = Clock::now();
                                                v = msg->twist.twist.linear.x;
                                                w = msg->twist.twist.angular.z;
                                                network.feedback(v, w);
                                                localization.feedback(v, w);
                                              });
    scanSub = node->create_subscription<Scan>(
        "/scan", rclcpp::SensorDataQoS(), [this](Scan::ConstSharedPtr msg) {
          if ((!mapping && !nav.enabled()) || msg->ranges.empty()) return;
          lastScan = Clock::now();
          if (std::any_of(msg->ranges.begin(), msg->ranges.end(), [&](float range) {
                return std::isfinite(range) && range > 0 && range >= msg->range_min &&
                       range < msg->range_max;
              }))
            lastValidScan = lastScan;
          scan = msg;
        });
    mapSub = node->create_subscription<Grid>(
        "/map", rclcpp::QoS(1).transient_local(), [this](Grid::ConstSharedPtr msg) {
          auto& i = msg->info;
          if ((!(mapping && slam.active()) && !nav.hasServer()) || msg->header.frame_id != "map" ||
              !i.width || !i.height || !(i.resolution > 0) ||
              size_t(i.width) * i.height != msg->data.size() || msg->data.size() > 16000000)
            return;
          renderer.submit(std::move(msg));
        });
    executor.add_node(node);
  }
  void run() {
    serve([this](auto path, auto body, bool post) { return route(path, body, post); },
          [this] {
            if (!chassis.start({"ros2", "launch", "jdbot_base_bringup",
                                "start_control_esp32_c6.launch.py", "publish_tf:=false",
                                "odom_topic:=odom_base", "wheel_base:=0.169",
                                "wheel_diameter:=0.065", "min_angular_speed:=0.05",
                                "min_linear_speed:=0.01", "use_cpp:=false",
                                "motor1_factor:=1.015", "motor2_factor:=1.0"}))
              throw std::runtime_error("Cannot launch chassis");
          },
          [this] {
            executor.spin_some(5ms);
            supervise();
            return !quitting && rclcpp::ok();
          });
    brake();
    nav.shutdown();
    saver.stop();
    slam.stop();
    lidar.stop();
    chassis.stop();
    // Service termination also has to process lifecycle service responses.
    const auto deadline = Clock::now() + 6s;
    while (nav.stopping() && rclcpp::ok() && Clock::now() < deadline) {
      executor.spin_once(20ms);
      nav.tick(false, false, false, nullptr);
    }
  }
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, interrupt);
  std::signal(SIGTERM, interrupt);
  int rc = 0;
  try {
    Robot().run();
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
