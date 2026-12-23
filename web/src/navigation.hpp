#pragma once
#include <filesystem>
#include <memory>
#include <nlohmann/json_fwd.hpp>
#include <string>

namespace rclcpp {
class Node;
}

// All calls and ROS callbacks run on the web node's single-threaded executor.
class Navigation {
 public:
  explicit Navigation(std::shared_ptr<rclcpp::Node> node);
  ~Navigation();
  static constexpr const char* defaultParams = "jdbot_diff_mppi_theta.yaml";
  std::string select(const std::filesystem::path& dir, const std::string& key,
                     const std::string& params);
  bool enabled() const;
  bool stopping() const;
  bool hasServer() const;
  bool busy() const;
  bool ready() const;
  bool localized() const;
  bool waitingPose() const;
  const std::string& mapFile() const;
  void invalidatePose();
  std::string tick(bool scan, bool chassis, bool grid, bool transform);
  void shutdown();
  void cancel();
  void heartbeat(const std::string& id);
  std::string setPose(double x, double y, double yaw, const std::string& owner,
                      bool automatic = false);
  nlohmann::json state() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
