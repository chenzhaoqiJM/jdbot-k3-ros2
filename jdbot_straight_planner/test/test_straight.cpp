#include <gtest/gtest.h>

#include "route.hpp"

namespace jdbot_straight_planner {
namespace {
Pose pose(double x, double y) {
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.;
  return p;
}

class Route : public ::testing::Test {
 protected:
  nav2_costmap_2d::Costmap2D map{140, 100, 0.05, -1., -1., 0};
  Pose a = pose(0, 0), b = pose(4, 2);
};

TEST_F(Route, ExactLineAndGoalHeading) {
  ASSERT_TRUE(clearSegment(map, a, b, .38));
  b.pose.orientation.z = 1.;
  b.pose.orientation.w = 0.;
  auto path = straightPath(a, b, .05);
  ASSERT_GT(path.poses.size(), 2u);
  EXPECT_EQ(path.poses.front().pose.position, a.pose.position);
  EXPECT_EQ(path.poses.back().pose, b.pose);
  auto last = a.pose.position;
  for (const auto& point : path.poses) {
    auto p = point.pose.position;
    EXPECT_NEAR(p.x, 2 * p.y, 1e-10);
    EXPECT_LE(std::hypot(p.x - last.x, p.y - last.y), .05 + 1e-10);
    last = p;
  }
}

TEST_F(Route, LiveObstacleAndUnknown) {
  for (auto cost : {nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE, nav2_costmap_2d::LETHAL_OBSTACLE,
                    nav2_costmap_2d::NO_INFORMATION}) {
    map.setCost(60, 40, cost);
    EXPECT_FALSE(clearSegment(map, a, b, .38));
    EXPECT_FALSE(clearSegment(map, b, a, .38));
    map.setCost(60, 40, 0);
    EXPECT_TRUE(clearSegment(map, a, b, .38));
  }
}

TEST_F(Route, SideClearanceAndEndCaps) {
  auto end = pose(4, 0);
  map.setCost(60, 27, 254);
  EXPECT_FALSE(clearSegment(map, a, end, .38));
  EXPECT_TRUE(clearSegment(map, a, end, .30));
  map.setCost(60, 27, 0);
  map.setCost(105, 20, 255);
  EXPECT_FALSE(clearSegment(map, a, end, .38));
  map.setCost(105, 20, 0);
  map.setCost(15, 20, 254);
  EXPECT_FALSE(clearSegment(map, a, end, .38));
}

TEST_F(Route, BoundariesAndShortGoalsUseFallback) {
  EXPECT_FALSE(clearSegment(map, a, a, .38));
  EXPECT_FALSE(clearSegment(map, a, pose(.01, .01), .38));
  EXPECT_FALSE(clearSegment(map, a, pose(-.8, .1), .38));
  EXPECT_FALSE(clearSegment(map, a, pose(7., 2.), .38));
  EXPECT_FALSE(clearSegment(map, a, b, 0.));
}

TEST_F(Route, StraightensLegsAndRoundsBothDirections) {
  map.setCost(60, 40, 254);
  Path raw;
  raw.poses = {a, pose(1., .07), pose(3., 0.), pose(4., .03), pose(4., 1.), b};
  for (int direction = 0; direction < 2; ++direction) {
    const auto path = refine(map, raw, raw.poses.front(), raw.poses.back(), Options{});
    ASSERT_GT(path.poses.size(), 100u);
    EXPECT_TRUE(valid(map, path.poses, .38));
    EXPECT_EQ(path.poses.back().pose, raw.poses.back().pose);
    EXPECT_LT(turns(path.poses).peak, .08);
    EXPECT_LT(turns(path.poses).total, turns(raw.poses).total);
    for (size_t i = 1; i < path.poses.size(); ++i)
      EXPECT_LE(distance(path.poses[i - 1], path.poses[i]), .050001);
    std::reverse(raw.poses.begin(), raw.poses.end());
  }
}

TEST_F(Route, FilletCannotClipInsideCorner) {
  const auto corner = pose(4, 0);
  auto wide = fillet(map, a, corner, b, Options{});
  ASSERT_FALSE(wide.empty());
  map.setCost(91, 28, 254);  // (3.575, 0.425), inside the turn
  ASSERT_TRUE(sweptClear(map, a, corner, .38));
  ASSERT_TRUE(sweptClear(map, corner, b, .38));
  EXPECT_FALSE(valid(map, wide, .38));
  auto tight = fillet(map, a, corner, b, Options{});
  ASSERT_FALSE(tight.empty());
  EXPECT_TRUE(valid(map, tight, .38));
  EXPECT_LT(distance(tight.front(), corner), distance(wide.front(), corner));
  map.setCost(94, 25, 254);
  EXPECT_TRUE(fillet(map, a, corner, b, Options{}).empty());
}

TEST_F(Route, RechecksSubCellStepsAndFallback) {
  Path raw;
  raw.poses = {a, pose(2., 0), pose(4., 0)};
  map.setCost(60, 25, 254);
  EXPECT_FALSE(sweptClear(map, a, raw.poses.back(), .38));
  EXPECT_TRUE(valid(map, raw.poses, .20));
  EXPECT_FALSE(refine(map, raw, a, raw.poses.back(), Options{}).poses.empty());
  map.setCost(60, 21, 255);
  EXPECT_FALSE(sweptClear(map, pose(2., 0.), pose(2.001, 0.), .20));
  EXPECT_FALSE(sweptClear(map, pose(2., 0.), pose(2., 0.), .20));
  EXPECT_TRUE(refine(map, raw, a, raw.poses.back(), Options{}).poses.empty());
}

TEST_F(Route, ReuseKeepsSuffixAndReactsToObstacles) {
  const auto end = pose(4., 0.);
  auto path = straightPath(a, end, .05);
  const auto start = pose(.421, .035);
  const auto trimmed = reuse(map, path, start, end, Options{});
  ASSERT_FALSE(trimmed.poses.empty());
  EXPECT_NEAR(trimmed.poses.front().pose.position.x, .421, 1e-8);
  EXPECT_NEAR(trimmed.poses.front().pose.position.y, 0., 1e-8);
  EXPECT_EQ(trimmed.poses[1], path.poses[9]);
  EXPECT_EQ(trimmed.poses.back(), end);
  map.setCost(90, 20, 254);
  EXPECT_TRUE(reuse(map, path, start, end, Options{}).poses.empty());
  map.setCost(90, 20, 255);
  EXPECT_TRUE(reuse(map, path, start, end, Options{}).poses.empty());
}

TEST_F(Route, DropCacheOnDriftNewGoalOrNewShortcut) {
  auto path = straightPath(a, b, .05);
  EXPECT_TRUE(reuse(map, path, pose(0, .22), b, Options{}).poses.empty());
  EXPECT_TRUE(reuse(map, path, a, pose(4., 2.02), Options{}).poses.empty());
  auto rotated = b;
  rotated.pose.orientation.z = 1.;
  rotated.pose.orientation.w = 0.;
  EXPECT_TRUE(reuse(map, path, a, rotated, Options{}).poses.empty());
  Options off;
  off.reuse_offset = 0.;
  EXPECT_TRUE(reuse(map, path, a, b, off).poses.empty());
  path.poses = {a, pose(4., 0.), b};
  map.setCost(60, 40, 254);
  EXPECT_FALSE(reuse(map, path, a, b, Options{}).poses.empty());
  map.setCost(60, 40, 0);
  EXPECT_TRUE(reuse(map, path, a, b, Options{}).poses.empty());
}

TEST_F(Route, ConstrainedEndpointDoesNotCreateKink) {
  auto end = pose(4., 0.);
  auto raw = straightPath(a, end, .05);
  map.setCost(100, 26, 254);
  auto out = refine(map, raw, a, pose(4., .023), Options{});
  ASSERT_FALSE(out.poses.empty());
  EXPECT_LT(turns(out.poses).peak, 1.e-5);
  EXPECT_EQ(out.poses.back().pose, end.pose);
}
}  // namespace
}  // namespace jdbot_straight_planner
