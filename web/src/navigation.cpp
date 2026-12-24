#include "navigation.hpp"

#include "map_library.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <cmath>
#include <future>
#include <fstream>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/srv/manage_lifecycle_nodes.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "process.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;
using Velocity = geometry_msgs::msg::Twist;
using Navigate = nav2_msgs::action::NavigateToPose;
using Handle = rclcpp_action::ClientGoalHandle<Navigate>;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Path = nav_msgs::msg::Path;
using Odom = nav_msgs::msg::Odometry;

struct Navigation::Impl {
  rclcpp::Node::SharedPtr node;
  rclcpp_action::Client<Navigate>::SharedPtr action;
  rclcpp::Publisher<Pose>::SharedPtr initial;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr updatePose;
  Clock::time_point nextUpdate{};
  rclcpp::Subscription<Pose>::SharedPtr amcl, prismPose, oflSeed;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr oflPose;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr oflState;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr globalSearch;
  std::string method, tracking;
  bool composition = true;
  std::string odomMode = defaultOdomMode;
  Clock::time_point lastFix{};
  geometry_msgs::msg::Pose fix;
  bool aligned(const json& robot) const {
    if (robot.is_null()) return false;
    const auto& q = fix.orientation;
    const auto yaw = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
    return std::hypot(robot[0].get<double>() - fix.position.x,
                      robot[1].get<double>() - fix.position.y) < .15 &&
           std::abs(std::remainder(robot[2].get<double>() - yaw, 2*M_PI)) < .14;
  }
  bool canLocate = false, lost = false;
  bool hasEstimate() const { return tracking == "tracking" || tracking == "predicting"; }
  bool freshFix() const {
    return hasEstimate() && Clock::now() - lastFix < 800ms;
  }
  rclcpp::Subscription<Odom>::SharedPtr odom;
  rclcpp::Subscription<Path>::SharedPtr plan;
  Process odometry, nav2;
  using Manage = nav2_msgs::srv::ManageLifecycleNodes;
  std::array<rclcpp::Client<Manage>::SharedPtr, 2> managers;
  size_t stoppingManager = managers.size();
  std::future<Manage::Response::SharedPtr> shutdownResult;
  Clock::time_point shutdownDeadline{};

  // The drive gate is already closed. Keep spinning Web callbacks while Nav2
  // dismantles bonds, first for navigation and then for localization.
  void progressShutdown() {
    if (stoppingManager == managers.size()) return;
    while (stoppingManager < managers.size() && nav2.active()) {
      auto& manager = managers[stoppingManager];
      try {
        if (shutdownResult.valid()) {
          if (shutdownResult.wait_for(0s) == std::future_status::ready) {
            if (!shutdownResult.get()->success)
              RCLCPP_WARN(node->get_logger(), "Shutdown failed: %s", manager->get_service_name());
          } else {
            if (Clock::now() < shutdownDeadline) return;
            manager->prune_pending_requests();
            RCLCPP_WARN(node->get_logger(), "Shutdown timeout: %s", manager->get_service_name());
          }
        } else if (manager->service_is_ready()) {
          auto req = std::make_shared<Manage::Request>();
          req->command = Manage::Request::SHUTDOWN;
          shutdownResult = manager->async_send_request(req).future;
          // The seven navigation servers need ~3 s on K3. Reserve the rest
          // of the Web shutdown window for map_server and localization.
          shutdownDeadline = Clock::now() + (stoppingManager == 0 ? 4500ms : 1500ms);
          return;
        }
      } catch (const std::exception& ex) {
        RCLCPP_WARN(node->get_logger(), "Lifecycle shutdown: %s", ex.what());
      }
      shutdownResult = {};
      ++stoppingManager;
    }
    shutdownResult = {};
    stoppingManager = managers.size();
    nav2.stop();
  }

  rclcpp::Publisher<Velocity>::SharedPtr drive;
  rclcpp::Subscription<Velocity>::SharedPtr navVelocity;
  Clock::time_point lastMotion{};
  Clock::time_point stage{}, lastOdom{}, pulse{}, requested{}, cancelling{}, lastCheck{};
  // 仅自主导航使用宽限期，速度转发与目标取消共用一个截止时间。
  static constexpr auto heartbeatTimeout = 15s;
  bool expired() const { return Clock::now() - pulse >= heartbeatTimeout; }
  std::string key, file, owner, status, stopReason;
  fs::path params;
  Handle::SharedPtr handle;
  size_t generation = 0;
  bool ready = false, localized = false, waitingPose = false;
  int64_t poseStamp = 0;
  bool autoSeed = false;
  double seedX = 0, seedY = 0, seedYaw = 0;
  json target = nullptr, distance = nullptr, route = json::array();

  explicit Impl(rclcpp::Node::SharedPtr n) : node(n) {
    managers[0] = node->create_client<Manage>("/lifecycle_manager_navigation/manage_nodes");
    managers[1] = node->create_client<Manage>("/lifecycle_manager_localization/manage_nodes");
    // Forward only while an accepted web goal owns the chassis. The smoother may
    // keep publishing for seconds after cancellation, including during teleop.
    drive = node->create_publisher<Velocity>("/cmd_vel", 1);
    navVelocity = node->create_subscription<Velocity>(
        "/jdbot_web/nav_cmd_vel", 1, [this](Velocity::ConstSharedPtr cmd) {
          if (cmd->linear.x != 0 || cmd->angular.z != 0) lastMotion = Clock::now();
          if (handle && !cancellingNow() && ready && localized && hasOdom() &&
              (method == "amcl" || freshFix()) && !expired())
            drive->publish(*cmd);
        });
    action = rclcpp_action::create_client<Navigate>(node, "/navigate_to_pose");
    updatePose = node->create_client<std_srvs::srv::Empty>("/request_nomotion_update");
    initial = node->create_publisher<Pose>("/initialpose", 10);
    amcl = node->create_subscription<Pose>(
        "/amcl_pose", rclcpp::QoS(1), [this](Pose::ConstSharedPtr msg) {
          if (method == "amcl" && waitingPose && msg->header.frame_id == "map" &&
              rclcpp::Time(msg->header.stamp).nanoseconds() >= poseStamp) {
            const auto& p = msg->pose.pose;
            const auto& q = p.orientation;
            const auto angle = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
            // A queued AMCL update from the old pose must not unlock goals.
            if (autoSeed && !(std::hypot(p.position.x - seedX, p.position.y - seedY) < .30 &&
                              std::abs(std::remainder(angle - seedYaw, 2*M_PI)) < .26)) return;
            localized = true;
            waitingPose = false;
            status = autoSeed ? "自动定位成功，请核对激光点与墙线" : "已收到定位更新，请核对位置";
          }
        });
    // 混合模式先等 OFL 发布本次初值。重定位时不能使用旧的 PRISM 位姿。
    oflSeed = node->create_subscription<Pose>(
        "/ofl/initialpose", rclcpp::QoS(1).transient_local(), [this](Pose::ConstSharedPtr msg) {
          const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
          if (method != "ofl_prism" || !nav2.active() || msg->header.frame_id != "map" ||
              stamp < poseStamp) return;
          const auto& p = msg->pose.pose;
          seedX = p.position.x;
          seedY = p.position.y;
          seedYaw = 2 * std::atan2(p.orientation.z, p.orientation.w);
          poseStamp = stamp;
          requested = Clock::now();
          lastFix = {};
          lost = lost || localized;
          localized = false;
          waitingPose = true;
          tracking = "confirming";
        });
    prismPose = node->create_subscription<Pose>(
        "/prism_loc/pose", 1, [this](Pose::ConstSharedPtr msg) {
          if (method != "ofl_prism" || !nav2.active()) return;
          if (tracking == "confirming") {
            const auto& p = msg->pose.pose;
            const double yaw = 2 * std::atan2(p.orientation.z, p.orientation.w);
            if (!(std::hypot(p.position.x - seedX, p.position.y - seedY) < .15 &&
                  std::abs(std::remainder(yaw - seedYaw, 2*M_PI)) < .14)) return;
          } else if (tracking != "tracking" && tracking != "lost") return;
          if (acceptFix(msg->header, msg->pose.pose)) tracking = "tracking";
        });
    globalSearch = node->create_client<std_srvs::srv::Empty>("/ofl/global_localization");
    oflState = node->create_subscription<std_msgs::msg::String>(
        "/ofl/status", 10, [this](std_msgs::msg::String::ConstSharedPtr msg) {
          if (!nav2.active()) return;
          if (method == "ofl_prism") {
            if (msg->data == "seeded") return;  // 实际初值从 /ofl/initialpose 获取。
          } else if (method != "ofl") return;
          tracking = msg->data;
          if (!hasEstimate()) {
            // Latch a loss across callbacks, even when a new fix arrives before tick().
            lost = lost || localized;
            lastFix = {};
            localized = false;
          }
        });
    oflPose = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/ofl/pose", 1, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
          if (method == "ofl" && nav2.active()) acceptFix(msg->header, msg->pose);
        });
    odom = node->create_subscription<Odom>(
        "/odom", rclcpp::SensorDataQoS(), [this](Odom::ConstSharedPtr msg) {
          if (odometry.active() && msg->header.frame_id == "odom" &&
              msg->child_frame_id == "base_footprint")
            lastOdom = Clock::now();
        });
    plan = node->create_subscription<Path>("/plan", 1, [this](Path::ConstSharedPtr msg) {
      if (owner.empty() || msg->header.frame_id != "map") return;
      route = json::array();
      for (size_t i = 0; i < msg->poses.size(); i += 1 + msg->poses.size() / 500) {
        auto& p = msg->poses[i].pose.position;
        route.push_back({p.x, p.y});
      }
    });
  }
  bool acceptFix(const std_msgs::msg::Header& header, const geometry_msgs::msg::Pose& pose) {
    const rclcpp::Time stamp(header.stamp);
    const double age = (node->now() - stamp).seconds();
    if (header.frame_id != "map" || stamp.nanoseconds() < poseStamp || age > .6 || age < -.1)
      return false;
    fix = pose;
    lastFix = Clock::now();
    return true;
  }
  bool hasOdom() const { return Clock::now() - lastOdom < 1500ms; }
  bool cancellingNow() const { return cancelling != Clock::time_point{}; }
  void recordStop(const std::string& reason) {
    if (!stopReason.empty()) return;  // 保留最早的故障，避免被后续取消回调覆盖。
    stopReason = reason;
    RCLCPP_WARN(node->get_logger(), "导航任务终止 goal=%zu method=%s reason=%s heartbeat_age_ms=%ld",
                generation, method.c_str(), reason.c_str(),
                static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                    Clock::now() - pulse).count()));
  }
  void finish(const std::string& text) {
    if (handle) drive->publish(Velocity{});
    ++generation;
    handle.reset();
    cancelling = {};
    owner.clear();
    distance = target = nullptr;
    route = json::array();
    status = text;
  }
  void fail(const std::string& reason) {
    recordStop(reason);
    finish("导航失败，请检查路径和定位");
  }
  void requestCancel() {
    if (!handle) return;
    try {
      action->async_cancel_goal(handle);
    } catch (const std::exception& ex) {
      RCLCPP_WARN(node->get_logger(), "%s", ex.what());
    }
  }
  void send(const geometry_msgs::msg::PoseStamped& pose) {
    const auto seq = ++generation;
    rclcpp_action::Client<Navigate>::SendGoalOptions opt;
    opt.goal_response_callback = [this, seq](Handle::SharedPtr h) {
      if (seq != generation) return;
      if (!h) return fail("Nav2 拒绝了目标，请检查定位和目标位置");
      handle = h;
      if (cancellingNow())
        requestCancel();
      else
        status = "导航中";
    };
    opt.feedback_callback = [this, seq](Handle::SharedPtr,
                                        std::shared_ptr<const Navigate::Feedback> fb) {
      if (seq == generation) distance = fb->distance_remaining;
    };
    opt.result_callback = [this, seq](const Handle::WrappedResult& result) {
      if (seq != generation) return;
      using Code = rclcpp_action::ResultCode;
      if (cancellingNow() || result.code == Code::CANCELED) {
        recordStop("Nav2 取消了目标");
        finish("导航已取消");
      } else if (result.code == Code::SUCCEEDED) {
        finish("已到达目标");
      } else {
        fail(result.code == Code::ABORTED ? "Nav2 执行失败（ABORTED）" : "Nav2 执行结果未知");
      }
    };
    Navigate::Goal goal;
    goal.pose = pose;
    action->async_send_goal(goal, opt);
  }
};

Navigation::Navigation(std::shared_ptr<rclcpp::Node> node) : impl(std::make_unique<Impl>(node)) {}
Navigation::~Navigation() = default;

std::string Navigation::select(const fs::path& dir, const std::string& key,
                               const std::string& params, const std::string& method, bool composition,
                               const std::string& odomMode) {
  if (odomMode != "fused" && odomMode != "lidar" && odomMode != "cartographer")
    return "不支持该里程计模式";
  if (method != "amcl" && method != "ofl" && method != "ofl_prism") return "不支持该定位方式";
  if (method == "ofl_prism") {
    try {
      ament_index_cpp::get_package_share_directory("prism_loc");
    } catch (const std::exception&) {
      return "未找到 PRISM-Loc，请先编译 prism_loc_core 和 prism_loc";
    }
  }
  if (params != defaultParams && params != "jdbot_diff_mppi_smac.yaml" &&
      params != "jdbot_diff_dev.yaml" && params != "jdbot_diff_rpp.yaml")
    return "不支持该导航参数文件";
  fs::path config;
  try {
    config = fs::path(ament_index_cpp::get_package_share_directory("jdbot_navigation")) /
             "config" / params;
    if (!fs::is_regular_file(config) || !std::ifstream(config))
      return "导航参数文件不存在或无法读取：" + params;
  } catch (const std::exception&) {
    return "无法读取 jdbot_navigation 的导航参数文件";
  }
  const auto file = library::lookup(dir, key);
  if (file.empty()) return "地图不存在或图像文件无效";
  auto& n = *impl;
  n.stopReason.clear();
  n.method = method;
  n.composition = composition;
  n.odomMode = odomMode;
  n.tracking = "searching";
  n.lastFix = {};
  n.poseStamp = n.node->now().nanoseconds();
  n.lost = n.canLocate = false;
  n.key = key;
  n.file = file.string();
  n.params = config;
  n.stage = Clock::now();
  n.lastOdom = {};
  n.ready = n.localized = n.waitingPose = false;
  n.finish("");
  return "";
}

bool Navigation::usesPrism() const { return impl->method == "ofl_prism"; }
bool Navigation::selfLocalizing() const { return impl->method == "ofl" || usesPrism(); }
bool Navigation::canLocate() const { return impl->canLocate && impl->hasOdom(); }
std::string Navigation::trackingPhase() const { return impl->tracking; }
std::string Navigation::resetSearch() {
  auto& n = *impl;
  if (!canLocate() || busy() || n.waitingPose || !n.globalSearch->service_is_ready())
    return "请等待定位节点就绪、当前目标或定位结束";
  n.globalSearch->prune_pending_requests();
  try {
    n.globalSearch->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  } catch (const std::exception&) {
    return "无法请求重新定位";
  }
  invalidatePose();
  n.lastFix = {};
  n.tracking = "searching";
  n.poseStamp = n.node->now().nanoseconds();
  return "";
}
bool Navigation::enabled() const { return !impl->key.empty(); }
bool Navigation::hasServer() const { return enabled() && impl->nav2.active(); }
bool Navigation::stopping() const {
  return impl->stoppingManager < impl->managers.size() || impl->odometry.stopping() ||
         impl->nav2.stopping();
}
bool Navigation::busy() const { return !impl->owner.empty(); }

bool Navigation::ready() const { return impl->ready && impl->hasOdom(); }
bool Navigation::localized() const { return impl->localized; }
bool Navigation::waitingPose() const { return impl->waitingPose; }
const std::string& Navigation::mapFile() const { return impl->file; }
void Navigation::invalidatePose() {
  impl->waitingPose = impl->localized = false;
  impl->status.clear();
}

void Navigation::cancel(const std::string& reason) {
  if (!busy() || impl->cancellingNow()) return;
  impl->cancelling = Clock::now();
  impl->recordStop(reason);
  impl->status = "取消中";
  impl->drive->publish(Velocity{});
  impl->requestCancel();
}
bool Navigation::heartbeat(const std::string& id, int64_t stamp) {
  auto& n = *impl;
  if (!busy() || n.cancellingNow() || n.expired() || id != n.owner) return false;
  // 按车端 /state 的采样时刻续期。重复、乱序和延迟到达的包不能延长断线时间。
  const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now().time_since_epoch()).count();
  if (stamp <= 0 || stamp > now || now - stamp >= 5000) return false;
  n.pulse = std::max(n.pulse, Clock::time_point(std::chrono::milliseconds(stamp)));
  return true;
}
void Navigation::shutdown(const std::string& reason) {
  cancel(reason);
  impl->finish("");
  impl->key.clear();
  impl->method.clear();
  impl->canLocate = false;
  impl->params.clear();
  impl->ready = impl->localized = impl->waitingPose = false;
  impl->odometry.stop();
  if (impl->composition && impl->nav2.active() && !impl->nav2.stopping()) {
    if (impl->stoppingManager == impl->managers.size()) impl->stoppingManager = 0;
    impl->progressShutdown();
  } else {
    impl->nav2.stop();
  }
}

std::string Navigation::tick(bool scan, bool chassis, bool grid, const json& robot,
                             bool lidarGap) {
  auto& n = *impl;
  const bool endedOdom = n.odometry.poll(), endedNav = n.nav2.poll();
  n.progressShutdown();
  if (!enabled()) return "";
  const auto now = Clock::now();
  if (endedOdom) return "激光里程计进程已退出";
  if (endedNav) return "Nav2 进程已退出";
  if (!chassis) return "底盘连接中断，已停止导航";
  if (scan && !n.odometry.active()) {
    // 两个启动文件都提供 /odom 和里程计 TF，只允许启动其中一个。
    std::vector<std::string> args;
    if (n.odomMode == "cartographer")
      args = {"ros2", "launch", "jdbot_slam", "cartographer_odom.launch.py"};
    else
      args = {"ros2", "launch", "cartographer_lidar_odometry", "lidar_odometry.launch.py",
              n.odomMode == "fused" ? "use_odometry:=true" : "use_odometry:=false"};
    if (!n.odometry.start(std::move(args))) return "无法启动激光里程计";
    n.stage = now;
  }
  if (n.odometry.active() && now - std::max(n.stage, n.lastOdom) > 35s)
    return "激光里程计 /odom 超时";
  if (scan && n.hasOdom() && !n.nav2.active()) {
    std::vector<std::string> args{"ros2", "launch", "jdbot_web", "web_nav.launch.xml",
                                  "map:=" + n.file, "params:=" + n.params.string()};
    args.emplace_back("localization:=" + n.method);
    args.emplace_back(n.composition ? "use_composition:=True" : "use_composition:=False");
    if (!n.nav2.start(std::move(args)))
      return "无法启动 Nav2";
    n.stage = now;
  }
  if (now - n.lastCheck > 150ms) {
    // OFL and PRISM-Loc can accept a manual seed before Nav2 has its first map -> odom.
    n.canLocate = grid && scan && n.hasOdom() && n.initial->get_subscription_count() &&
                  (!selfLocalizing() || n.globalSearch->service_is_ready());
    n.ready = n.canLocate && n.navVelocity->get_publisher_count() && n.action->action_server_is_ready();
    n.lastCheck = now;
  }
  const auto lossReason = [&]() -> const char* {
    if (!scan || lidarGap) return "雷达异常，/scan 中断或无有效测距";
    if (!n.hasOdom()) return "激光里程计 /odom 超时";
    if (robot.is_null()) return "定位丢失，地图 TF 不可用";
    return "定位丢失，跟踪中断或位姿超时";
  };
  if (selfLocalizing()) {
    if (n.lost || (n.localized && (!n.freshFix() || robot.is_null() || !canLocate()))) {
      cancel(lossReason());
      n.localized = n.lost = false;
      n.lastFix = {};
      if (n.hasEstimate()) n.tracking = "lost";
      n.status = "跟踪中断，请核对重新定位结果";
    }
    // On relocalization TF may still contain a previous, future-dated correction.
    if (!n.localized && n.freshFix() && canLocate() && n.aligned(robot)) {
      if (!busy()) n.status.clear();
      n.localized = true;
      n.waitingPose = false;
    }
    if (n.tracking == "failed") n.waitingPose = false;
  }
  if (hasServer() && !n.ready && !(selfLocalizing() && canLocate() && !n.localized) &&
      now - n.stage > 100s)
    return "Nav2 未就绪，请检查地图和节点日志";
  if (busy()) {
    if (!n.localized || !scan || !n.hasOdom() || robot.is_null() || !n.canLocate)
      cancel(lossReason());
    else if (!n.ready)
      cancel("Nav2 未就绪，速度输出或动作服务不可用");
    else if (n.expired())
      cancel("网页心跳超时");
    if (n.cancellingNow() && now - n.cancelling > 2s) return "取消目标未确认，已关闭导航";
    if (!n.handle && now - n.requested > 6s) return "Nav2 未确认目标，已关闭导航";
  }
  // AMCL may first integrate a buffered scan stamped before the user's reset.
  // While stationary it then needs another update to publish a fresh pose.
  if (!selfLocalizing() && n.waitingPose && now >= n.nextUpdate && n.updatePose->service_is_ready()) {
    n.updatePose->prune_pending_requests();
    n.updatePose->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
    n.nextUpdate = now + 1s;
  }
  if (n.waitingPose && now - n.requested > 8s) {
    n.waitingPose = false;
    if (n.method == "ofl_prism") {
      n.lastFix = {};
      n.tracking = "failed";
    }
    n.status = "未收到定位更新，请重新设置初始位姿";
  }
  return "";
}

std::string Navigation::setPose(double x, double y, double yaw, const std::string& owner,
                                bool automatic) {
  auto& n = *impl;
  const bool available = selfLocalizing() && owner.empty() ? canLocate() : ready();
  if (busy() || !available)
    return "定位或导航未就绪，或已有目标";
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "map";
  msg.header.stamp = n.node->now();
  msg.pose.position.x = x;
  msg.pose.position.y = y;
  msg.pose.orientation.z = std::sin(yaw / 2);
  msg.pose.orientation.w = std::cos(yaw / 2);
  n.requested = Clock::now();
  if (owner.empty()) {
    Pose init;
    init.header = msg.header;
    init.pose.pose = msg.pose;
    n.autoSeed = automatic;
    n.seedX = x;
    n.seedY = y;
    n.seedYaw = yaw;
    init.pose.covariance[0] = init.pose.covariance[7] = automatic ? 0.04 : 0.25;
    init.pose.covariance[35] = automatic ? 0.03 : 0.0685;
    n.localized = false;
    n.waitingPose = true;
    n.nextUpdate = n.requested + 400ms;
    n.poseStamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (selfLocalizing()) {
      n.lastFix = {};
      n.tracking = "manual";
      n.status = usesPrism() ? "等待 PRISM-Loc 定位" : "等待 OFL 匹配";
    } else {
      n.status = "等待 AMCL 定位更新";
    }
    n.initial->publish(init);
  } else {
    if (!n.localized || (selfLocalizing() && !n.freshFix())) return "请先设置初始位姿";
    if (Clock::now() - n.lastMotion < 500ms) return "请等待上一目标的速度输出结束";
    for (auto& pub : n.node->get_publishers_info_by_topic("/cmd_vel")) {
      if (pub.node_name() != "jdbot_web") return "其他节点正在发布底盘速度，无法接管导航";
    }
    n.stopReason.clear();
    n.owner = owner;
    n.target = {x, y, yaw};
    n.pulse = n.requested;
    n.status = "发送目标中";
    try {
      n.send(msg);
    } catch (const std::exception&) {
      n.fail("Nav2 发送目标失败");
      return n.status;
    }
  }
  return "";
}

json Navigation::state() const {
  auto& n = *impl;
  return {{"use_composition", n.composition}, {"odom_mode", n.odomMode},
          {"use_wheel_odom", n.odomMode == "fused"},
          {"method", n.method}, {"canLocate", selfLocalizing() ? canLocate() : ready()},
          {"map", n.key},       {"odom", enabled() && n.hasOdom()},
          {"ready", n.ready},   {"localized", n.localized},
          {"status", n.status}, {"busy", busy()}, {"stop_reason", n.stopReason},
          {"heartbeat_timeout_s", Impl::heartbeatTimeout.count()},
          {"heartbeat_age_ms", busy() ? std::chrono::duration_cast<std::chrono::milliseconds>(
              Clock::now() - n.pulse).count() : 0},
          {"target", n.target}, {"distance", n.distance},
          {"plan", n.route},    {"params", n.params.filename().string()}};
}
