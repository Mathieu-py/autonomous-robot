#include "robot_nav/safety_stop.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <vector>

using robot_nav::must_stop;
using robot_nav::point_in_base;
using robot_nav::Pose2d;
using robot_nav::Velocity;

namespace {
constexpr double kRobotRadiusM = 0.127;
constexpr Velocity kCruising{0.2, 0.0};
constexpr double kFreshReactionS = 0.15;  // a 0.1 s old scan, a 0.05 s period
}  // namespace

// At 0.2 m/s it travels 0.07 m before it could stop, so it stops for anything
// up to 0.127 + 0.01 + 0.07 = 0.207 m ahead of its centre.
TEST(SafetyStop, StopsForAHandWithinItsStoppingDistance) {
  EXPECT_TRUE(must_stop({{0.20, 0.0}}, kCruising, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, DrivesOnPastAHandFurtherOff) {
  EXPECT_FALSE(must_stop({{0.22, 0.0}}, kCruising, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, StopsSoonerWhenFaster) {
  EXPECT_FALSE(must_stop({{0.20, 0.0}}, {0.05, 0.0}, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, LooksFurtherOnAnOlderScan) {
  EXPECT_FALSE(must_stop({{0.22, 0.0}}, kCruising, kRobotRadiusM, kFreshReactionS));
  EXPECT_TRUE(must_stop({{0.22, 0.0}}, kCruising, kRobotRadiusM, kFreshReactionS + 0.2));
}

TEST(SafetyStop, IgnoresWhatIsBehindWhenGoingForward) {
  EXPECT_FALSE(must_stop({{-0.2, 0.0}}, kCruising, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, ChecksBehindWhenReversing) {
  EXPECT_TRUE(must_stop({{-0.15, 0.0}}, {-0.08, 0.0}, kRobotRadiusM, kFreshReactionS));
  EXPECT_FALSE(must_stop({{0.15, 0.0}}, {-0.08, 0.0}, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, NeverStopsATurnOnTheSpot) {
  EXPECT_FALSE(must_stop({{0.13, 0.0}}, {0.0, 1.0}, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, LetsItDriveAwayFromSomethingAlreadyNear) {
  EXPECT_FALSE(must_stop({{-0.14, 0.0}}, kCruising, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, FollowsTheArcOfATurn) {
  // Curving left at 1 rad/s, it misses a point it would hit going straight.
  EXPECT_TRUE(must_stop({{0.19, -0.06}}, {0.2, 0.0}, kRobotRadiusM, kFreshReactionS));
  EXPECT_FALSE(must_stop({{0.19, -0.06}}, {0.2, 1.0}, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, SeesAheadThroughALidarMountedBackwards) {
  const Pose2d laser{-0.045, -0.010, std::numbers::pi};  // as robot.urdf.xacro
  const auto ahead = point_in_base(laser, 0.245, std::numbers::pi);
  EXPECT_NEAR(ahead.x_m, 0.200, 1e-9);
  EXPECT_NEAR(ahead.y_m, -0.010, 1e-9);
  EXPECT_TRUE(must_stop({ahead}, kCruising, kRobotRadiusM, kFreshReactionS));
  const auto behind = point_in_base(laser, 0.245, 0.0);
  EXPECT_NEAR(behind.x_m, -0.290, 1e-9);
  EXPECT_FALSE(must_stop({behind}, kCruising, kRobotRadiusM, kFreshReactionS));
}

TEST(SafetyStop, StopsCreepingIntoAWallAtAShallowAngle) {
  // A wall closing in at 5 degrees: each check sees it only a little nearer.
  const Velocity creeping{0.05, 0.0};
  const double slope = std::tan(5.0 * std::numbers::pi / 180.0);
  double x_m = 0.0;
  for (; x_m < 1.5; x_m += creeping.speed_mps * 0.05) {
    std::vector<robot_nav::Point2d> wall;
    for (double s = -0.3; s <= 0.6; s += 0.005) {
      wall.push_back({s, 0.20 - (x_m + s) * slope});
    }
    if (must_stop(wall, creeping, kRobotRadiusM, kFreshReactionS)) {
      break;
    }
  }
  const double edge_m = (0.20 - x_m * slope) * std::cos(std::atan(slope)) - kRobotRadiusM;
  EXPECT_GT(edge_m, 0.005);
}
