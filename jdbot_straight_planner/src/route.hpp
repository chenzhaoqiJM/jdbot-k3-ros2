#pragma once

#include <vector>

#include "straight.hpp"

namespace jdbot_straight_planner {
using Grid = nav2_costmap_2d::Costmap2D;
using Points = std::vector<Pose>;
struct Options {
  double clearance = .38;
  double minimum = .20;
  double corner_radius = .65;
  double reuse_offset = .06;
  double shortcut_gain = .20;
};

inline Pose interpolate(const Pose& a, const Pose& b, double t) {
  Pose p = a;
  p.pose.position.x += t * (b.pose.position.x - a.pose.position.x);
  p.pose.position.y += t * (b.pose.position.y - a.pose.position.y);
  return p;
}
inline Pose project(const Pose& p, const Pose& a, const Pose& b) {
  const double x = b.pose.position.x - a.pose.position.x;
  const double y = b.pose.position.y - a.pose.position.y;
  const double l2 = x * x + y * y;
  if (l2 < 1.e-12) return a;
  return interpolate(a, b,
                     std::clamp(((p.pose.position.x - a.pose.position.x) * x +
                                 (p.pose.position.y - a.pose.position.y) * y) /
                                    l2,
                                0., 1.));
}
inline double heading(const Pose& a, const Pose& b) {
  return std::atan2(b.pose.position.y - a.pose.position.y, b.pose.position.x - a.pose.position.x);
}
inline bool valid(const Grid& map, const Points& points, double clearance) {
  if (points.empty()) return false;
  if (points.size() == 1) return sweptClear(map, points.front(), points.front(), clearance);
  for (size_t i = 1; i < points.size(); ++i)
    if (!sweptClear(map, points[i - 1], points[i], clearance)) return false;
  return true;
}

// Split obstructed chords at the original path's largest departure. Keep short
// or constrained stretches intact. Bound recursion on very long grid paths.
inline void simplify(const Grid& map, const Points& p, size_t first, size_t last, double clearance,
                     Points& knots, int depth = 0) {
  if (last == first + 1 || depth >= 16) {
    knots.insert(knots.end(), p.begin() + first + 1, p.begin() + last + 1);
    return;
  }
  if (clearSegment(map, p[first], p[last], clearance)) {
    knots.push_back(p[last]);
    return;
  }
  size_t split = (first + last) / 2;
  double largest = map.getResolution() * .25;
  for (size_t i = first + 1; i < last; ++i) {
    const double d = distance(p[i], project(p[i], p[first], p[last]));
    if (d > largest) {
      largest = d;
      split = i;
    }
  }
  simplify(map, p, first, split, clearance, knots, depth + 1);
  simplify(map, p, split, last, clearance, knots, depth + 1);
}

// Insert a tangent circular fillet. Each corner consumes at most 48% of
// either adjacent edge so successive fillets can never overlap.
inline Points fillet(const Grid& map, const Pose& a, const Pose& b, const Pose& c,
                     const Options& opt) {
  const double in = heading(a, b), turn = std::remainder(heading(b, c) - in, 2. * std::acos(-1.));
  const double angle = std::abs(turn);
  if (angle < .008 || angle > 2.6) return {};
  const double l = distance(a, b), r = distance(b, c), factor = std::tan(angle * .5);
  double radius = std::min(opt.corner_radius, .48 * std::min(l, r) / factor);
  for (int attempt = 0; attempt < 5 && radius >= .25; ++attempt, radius *= .8) {
    const double trim = radius * factor;
    const auto entry = interpolate(b, a, trim / l);
    const auto exit = interpolate(b, c, trim / r);
    const int steps =
        std::max(2, static_cast<int>(std::ceil(radius * angle / (.5 * map.getResolution()))));
    Points arc{entry};
    const double signed_radius = std::copysign(radius, turn);
    for (int j = 1; j < steps; ++j) {
      const double h = in + turn * j / steps;
      auto q = entry;
      q.pose.position.x += signed_radius * (std::sin(h) - std::sin(in));
      q.pose.position.y += signed_radius * (std::cos(in) - std::cos(h));
      arc.push_back(q);
    }
    arc.push_back(exit);
    if (valid(map, arc, opt.clearance)) return arc;
  }
  return {};
}

inline Path optimize(const Grid& map, const Path& raw, const Options& opt) {
  if (raw.poses.size() < 3) return raw;
  Points knots{raw.poses.front()};
  simplify(map, raw.poses, 0, raw.poses.size() - 1, opt.clearance, knots);
  Points shape{knots.front()};
  for (size_t i = 1; i + 1 < knots.size(); ++i) {
    const auto arc = fillet(map, knots[i - 1], knots[i], knots[i + 1], opt);
    if (arc.empty()) {
      // Do not introduce a sharp kink where a clearance check vetoed the arc.
      double turn = heading(knots[i], knots[i + 1]) - heading(knots[i - 1], knots[i]);
      if (std::abs(std::remainder(turn, 2. * std::acos(-1.))) > .20) return raw;
      shape.push_back(knots[i]);
    } else
      shape.insert(shape.end(), arc.begin(), arc.end());
  }
  shape.push_back(knots.back());
  Path result;
  result.header = raw.header;
  for (size_t i = 1; i < shape.size(); ++i) {
    if (distance(shape[i - 1], shape[i]) < 1e-7) continue;
    const auto line = straightPath(shape[i - 1], shape[i], map.getResolution());
    result.poses.insert(result.poses.end(), line.poses.begin(), line.poses.end() - 1);
  }
  result.poses.push_back(raw.poses.back());
  for (auto& p : result.poses) p.header = result.header;
  return result;
}

struct Turns {
  double peak = 0., total = 0.;
};
inline Turns turns(const Points& points) {
  Turns t;
  for (size_t i = 2; i < points.size(); ++i) {
    const double d = std::abs(
        std::remainder(heading(points[i - 1], points[i]) - heading(points[i - 2], points[i - 1]),
                       2. * std::acos(-1.)));
    t.peak = std::max(t.peak, d);
    t.total += d;
  }
  return t;
}

// Align grid endpoints only where the full shortcut clearance is available.
// A short final edge to the exact target can otherwise introduce a sharp turn.
inline Path refine(const Grid& map, const Path& raw, const Pose& start, const Pose& goal,
                   const Options& limits) {
  if (raw.poses.empty()) return Path{};
  auto safe = [&](const Path& p) {
    return sweptClear(map, start, p.poses.front(), limits.minimum) &&
           valid(map, p.poses, limits.minimum);
  };
  if (raw.poses.size() >= 3) {
    auto seed = raw;
    auto& p = seed.poses;
    if (distance(start, p.front()) <= map.getResolution() &&
        sweptClear(map, start, p[1], limits.clearance))
      p.front() = start;
    if (distance(goal, p.back()) <= map.getResolution() &&
        sweptClear(map, goal, p[p.size() - 2], limits.clearance))
      p.back() = goal;
    auto candidate = optimize(map, seed, limits);
    const auto before = turns(raw.poses), after = turns(candidate.poses);
    if (after.peak <= before.peak + 1e-4 && after.total <= before.total + 1e-4 && safe(candidate))
      return candidate;
  }
  return safe(raw) ? raw : Path{};
}

// Trim only the prefix. A near crossing farther down the route must not
// jump the robot to another branch. Check the join and every remaining edge.
inline Path reuse(const Grid& map, const Path& cached, const Pose& start, const Pose& goal,
                  const Options& opt) {
  const auto& p = cached.poses;
  if (p.size() < 3 || opt.reuse_offset <= 0 || distance(goal, p.back()) > 1e-5 ||
      goal.pose.orientation != p.back().pose.orientation ||
      distance(start, goal) < 2 * map.getResolution())
    return Path{};
  double best = opt.reuse_offset, along = 0;
  size_t next = 0;
  Pose join;
  for (size_t i = 1; i < p.size() && along < 1.2; ++i) {
    const auto q = project(start, p[i - 1], p[i]);
    const double d = distance(q, start);
    if (d < best) {
      best = d;
      join = q;
      next = i;
    }
    along += distance(p[i - 1], p[i]);
  }
  if (!next || !sweptClear(map, start, join, opt.clearance)) return Path{};
  if (distance(join, p[next]) < 1e-5) ++next;
  if (next >= p.size()) return Path{};
  Path result;
  result.header = start.header;
  result.poses.push_back(join);
  result.poses.insert(result.poses.end(), p.begin() + next, p.end());
  if (!valid(map, result.poses, opt.clearance)) return Path{};
  double length = 0.;
  for (size_t i = 1; i < result.poses.size(); ++i)
    length += distance(result.poses[i - 1], result.poses[i]);
  if (length > distance(start, goal) + opt.shortcut_gain &&
      clearSegment(map, start, goal, opt.clearance))
    return Path{};
  for (auto& q : result.poses) q.header = result.header;
  return result;
}
}  // namespace jdbot_straight_planner
