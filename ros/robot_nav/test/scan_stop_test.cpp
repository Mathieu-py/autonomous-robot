#include "robot_nav/scan_stop.hpp"

#include <gtest/gtest.h>

#include <numbers>
#include <vector>

using robot_nav::is_in_the_way;
using robot_nav::Point2d;
using robot_nav::point_in_base;
using robot_nav::Pose2d;

namespace {
constexpr double kRobotRadiusM = 0.12;
constexpr double kCruiseSpeedMps = 0.2;
constexpr double kFreshReactionS = 0.15;  // a 0.1 s old scan, a 0.05 s period
}  // namespace

TEST(ScanStop, StopsForSomethingStraightAhead) {
  EXPECT_TRUE(is_in_the_way({{0.20, 0.0}}, kCruiseSpeedMps, kRobotRadiusM,
                            kFreshReactionS));
}

TEST(ScanStop, PassesSomethingBesideItsPath) {
  EXPECT_FALSE(is_in_the_way({{0.20, 0.13}, {0.20, -0.13}}, kCruiseSpeedMps,
                             kRobotRadiusM, kFreshReactionS));
}

TEST(ScanStop, IgnoresSomethingBehind) {
  EXPECT_FALSE(is_in_the_way({{-0.20, 0.0}}, kCruiseSpeedMps, kRobotRadiusM,
                             kFreshReactionS));
}

TEST(ScanStop, LooksFurtherAheadWhenFaster) {
  // At 0.05 m/s it needs 0.18 m from its centre; at 0.2 m/s, 0.24 m.
  const std::vector<Point2d> wall_ahead{{0.21, 0.0}};
  EXPECT_FALSE(is_in_the_way(wall_ahead, 0.05, kRobotRadiusM, kFreshReactionS));
  EXPECT_TRUE(is_in_the_way(wall_ahead, kCruiseSpeedMps, kRobotRadiusM,
                            kFreshReactionS));
}

TEST(ScanStop, LooksFurtherAheadOnAnOlderScan) {
  // At 0.2 m/s, a scan 0.2 s older moves the reach from 0.24 to 0.28 m.
  const std::vector<Point2d> wall_ahead{{0.26, 0.0}};
  EXPECT_FALSE(is_in_the_way(wall_ahead, kCruiseSpeedMps, kRobotRadiusM,
                             kFreshReactionS));
  EXPECT_TRUE(is_in_the_way(wall_ahead, kCruiseSpeedMps, kRobotRadiusM,
                            kFreshReactionS + 0.2));
}

TEST(ScanStop, SeesAheadThroughALidarMountedBackwards) {
  const Pose2d laser{-0.045, -0.010, std::numbers::pi};  // as robot.urdf.xacro
  const Point2d ahead = point_in_base(laser, 0.245, std::numbers::pi);
  EXPECT_NEAR(ahead.x_m, 0.200, 1e-9);
  EXPECT_NEAR(ahead.y_m, -0.010, 1e-9);
  EXPECT_TRUE(
      is_in_the_way({ahead}, kCruiseSpeedMps, kRobotRadiusM, kFreshReactionS));
  const Point2d behind = point_in_base(laser, 0.245, 0.0);
  EXPECT_NEAR(behind.x_m, -0.290, 1e-9);
  EXPECT_FALSE(
      is_in_the_way({behind}, kCruiseSpeedMps, kRobotRadiusM, kFreshReactionS));
}
