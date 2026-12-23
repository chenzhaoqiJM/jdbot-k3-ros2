#pragma once
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nlohmann/json_fwd.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <memory>
#include <string>
#include "process.hpp"

class Navigation;
namespace tf2_ros {
class Buffer;
}

// All public calls are serialized by the Web executor. The worker never
// publishes a pose or touches ROS. Only the active session may use its result.
class Localization {
 public:
  explicit Localization(Navigation& nav);
  ~Localization();
  void start(const std::string& file);
  void reset();
  bool active() const;
  std::string retry();
  void manual();
  void feedback(double v, double w);
  void tick(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr& grid,
            const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan, tf2_ros::Buffer& tf,
            int64_t nowNs);
  nlohmann::json state() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
