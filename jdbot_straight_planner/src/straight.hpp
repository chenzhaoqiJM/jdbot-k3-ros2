#pragma once

#include <algorithm>
#include <cmath>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav_msgs/msg/path.hpp>

namespace jdbot_straight_planner {
using Pose = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;

// The caller holds the global costmap lock. Check the entire swept segment,
// including both end caps. Inflate by half a cell diagonal so that even a
// cell touched only at its corner cannot be skipped between path samples.
inline bool sweptClear(const nav2_costmap_2d::Costmap2D& map, const Pose& start, const Pose& goal,
                       double clearance) {
  const auto& a = start.pose.position;
  const auto& b = goal.pose.position;
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double length2 = dx * dx + dy * dy;
  const double res = map.getResolution();
  if (!std::isfinite(length2) || !(clearance > 0) || !std::isfinite(clearance)) return false;

  const double half_cell = std::sqrt(0.5) * res;
  const double radius = clearance + half_cell;
  unsigned int left, bottom, right, top;
  if (!map.worldToMap(std::min(a.x, b.x) - radius, std::min(a.y, b.y) - radius, left, bottom) ||
      !map.worldToMap(std::max(a.x, b.x) + radius, std::max(a.y, b.y) + radius, right, top))
    return false;

  for (unsigned int y = bottom; y <= top; ++y) {
    for (unsigned int x = left; x <= right; ++x) {
      const auto cost = map.getCost(x, y);
      if (cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) continue;
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      const double t =
          length2 == 0. ? 0. : std::clamp(((wx - a.x) * dx + (wy - a.y) * dy) / length2, 0., 1.);
      const double ex = wx - (a.x + t * dx), ey = wy - (a.y + t * dy);
      // Inscribed cells already include robot radius. Lethal and unknown
      // cells require the full centerline clearance.
      const double limit =
          cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ? half_cell : radius;
      if (ex * ex + ey * ey <= limit * limit) return false;
    }
  }
  return true;
}

inline double distance(const Pose& a, const Pose& b) {
  return std::hypot(a.pose.position.x - b.pose.position.x, a.pose.position.y - b.pose.position.y);
}

inline bool clearSegment(const nav2_costmap_2d::Costmap2D& map, const Pose& a, const Pose& b,
                         double clearance) {
  return distance(a, b) >= map.getResolution() && sweptClear(map, a, b, clearance);
}

inline Path straightPath(const Pose& start, const Pose& goal, double spacing) {
  Path path;
  path.header = start.header;
  const auto& a = start.pose.position;
  const auto& b = goal.pose.position;
  const double dx = b.x - a.x, dy = b.y - a.y;
  const int count = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / spacing)));
  path.poses.reserve(count + 1);
  Pose p = start;
  const double half_yaw = std::atan2(dy, dx) / 2;
  p.pose.orientation.x = p.pose.orientation.y = 0.;
  p.pose.orientation.z = std::sin(half_yaw);
  p.pose.orientation.w = std::cos(half_yaw);
  for (int i = 0; i < count; ++i) {
    const double t = static_cast<double>(i) / count;
    p.pose.position.x = a.x + t * dx;
    p.pose.position.y = a.y + t * dy;
    path.poses.push_back(p);
  }
  path.poses.push_back(goal);
  path.poses.back().header = path.header;
  return path;
}
}  // namespace jdbot_straight_planner
