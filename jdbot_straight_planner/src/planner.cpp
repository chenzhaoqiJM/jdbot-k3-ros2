#include <chrono>
#include <mutex>
#include <nav2_core/global_planner.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <pluginlib/class_loader.hpp>

#include "route.hpp"

namespace jdbot_straight_planner {
class StraightPlanner final : public nav2_core::GlobalPlanner {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    auto node = parent.lock();
    if (!node) throw std::runtime_error("Planner node expired");
    auto read = [&](const std::string& suffix, double& value, double min, double max) {
      const auto key = name + "." + suffix;
      nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(value));
      value = node->get_parameter(key).as_double();
      if (!std::isfinite(value) || value < min || value > max)
        throw std::invalid_argument(key + " outside valid range");
    };
    read("straight_clearance", opts_.clearance, .05, 5.);
    read("minimum_clearance", opts_.minimum, .05, opts_.clearance);
    read("corner_radius", opts_.corner_radius, .25, 5.);
    read("reuse_max_offset", opts_.reuse_offset, 0., .15);
    read("reuse_shortcut_gain", opts_.shortcut_gain, 0., 2.);
    clock_ = node->get_clock();
    costmap_ = costmap;
    // Use the same GridBased namespace and live costmap as the original planner.
    smac_ = loader_.createSharedInstance("nav2_smac_planner/SmacPlanner2D");
    smac_->configure(parent, name, tf, costmap);
  }

  void activate() override { smac_->activate(); }
  void deactivate() override {
    std::lock_guard<std::mutex> lock(mutex_);
    cached_ = Path{};
    smac_->deactivate();
  }
  void cleanup() override {
    std::lock_guard<std::mutex> lock(mutex_);
    cached_ = Path{};
    smac_->cleanup();
    smac_.reset();
    costmap_.reset();
    clock_.reset();
  }

  Path createPlan(const Pose& start, const Pose& goal) override {
    std::lock_guard<std::mutex> guard(mutex_);
    auto* map = costmap_->getCostmap();
    auto origin = start;
    origin.header.frame_id = costmap_->getGlobalFrameID();
    origin.header.stamp = clock_->now();
    Options limits = opts_;
    auto updateLimits = [&] {
      const double radius = costmap_->getLayeredCostmap()->getCircumscribedRadius();
      limits.minimum = std::max(opts_.minimum, radius);
      limits.clearance = std::max(opts_.clearance, limits.minimum);
    };
    Path previous;
    std::swap(previous, cached_);
    {
      std::lock_guard<Grid::mutex_t> lock(*map->getMutex());
      updateLimits();
      if (Clock::now() - last_ < std::chrono::milliseconds(2500) &&
          previous.header.frame_id == origin.header.frame_id) {
        auto kept = reuse(*map, previous, origin, goal, limits);
        if (!kept.poses.empty()) return remember(std::move(kept));
      }
      if (clearSegment(*map, origin, goal, limits.clearance))
        return remember(straightPath(origin, goal, map->getResolution()));
    }
    // Smac owns its own locks. Recheck the live grid after the search.
    auto raw = smac_->createPlan(start, goal);
    if (raw.poses.empty()) return raw;
    std::lock_guard<Grid::mutex_t> lock(*map->getMutex());
    updateLimits();
    return remember(refine(*map, raw, origin, goal, limits));
  }

 private:
  using Clock = std::chrono::steady_clock;
  Path remember(Path path) {
    cached_ = path;
    last_ = Clock::now();
    return path;
  }
  std::mutex mutex_;
  Clock::time_point last_{};
  Options opts_;
  Path cached_;
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader_{"nav2_core", "nav2_core::GlobalPlanner"};
  nav2_core::GlobalPlanner::Ptr smac_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp::Clock::SharedPtr clock_;
};
}  // namespace jdbot_straight_planner

PLUGINLIB_EXPORT_CLASS(jdbot_straight_planner::StraightPlanner, nav2_core::GlobalPlanner)
