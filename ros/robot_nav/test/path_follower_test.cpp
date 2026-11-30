#include "robot_nav/path_follower.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <vector>

#include "robot_nav/velocity_ramp.hpp"

using robot_nav::PathFollower;
using robot_nav::Pose2d;
using robot_nav::Velocity;
using robot_nav::VelocityRamp;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kPeriodS = 0.05;

// Points every 5 cm along x from 0 to length_m, the last facing goal_yaw_rad.
std::vector<Pose2d> straight_path(double length_m, double goal_yaw_rad = 0.0) {
  std::vector<Pose2d> path;
  for (int i = 0; i * 0.05 <= length_m + 1e-9; ++i) {
    path.push_back({i * 0.05, 0.0, 0.0});
  }
  path.back().yaw_rad = goal_yaw_rad;
  return path;
}

// 1 m along x, then 1 m along y, ending facing along y.
std::vector<Pose2d> l_shaped_path() {
  std::vector<Pose2d> path = straight_path(1.0);
  for (int i = 1; i <= 20; ++i) {
    path.push_back({1.0, i * 0.05, kPi / 2});
  }
  return path;
}

// Drives a robot that moves exactly as commanded until the follower stops.
Pose2d drive(PathFollower& follower, Pose2d robot, double max_s) {
  VelocityRamp ramp;
  for (double t_s = 0.0; t_s < max_s; t_s += kPeriodS) {
    const Velocity command =
        ramp.step_toward(follower.velocity_from(robot), kPeriodS);
    robot.x_m += command.speed_mps * std::cos(robot.yaw_rad) * kPeriodS;
    robot.y_m += command.speed_mps * std::sin(robot.yaw_rad) * kPeriodS;
    robot.yaw_rad += command.turn_radps * kPeriodS;
    if (follower.is_stopped() && ramp.current() == Velocity{}) {
      break;
    }
  }
  return robot;
}

double heading_error_rad(const Pose2d& robot, double yaw_rad) {
  return std::abs(std::remainder(robot.yaw_rad - yaw_rad, 2.0 * kPi));
}

}  // namespace

TEST(PathFollower, StaysStoppedWithNoPath) {
  PathFollower follower;
  EXPECT_EQ(follower.velocity_from({0.0, 0.0, 0.0}), Velocity{});
  EXPECT_TRUE(follower.is_stopped());
}

TEST(PathFollower, DrivesAtCruiseSpeedAlongAStraightPath) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity = follower.velocity_from({0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(velocity.speed_mps, PathFollower::kCruiseSpeedMps);
  EXPECT_NEAR(velocity.turn_radps, 0.0, 1e-12);
}

TEST(PathFollower, SteersLeftTowardsAPathOnItsLeft) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity = follower.velocity_from({0.0, -0.1, 0.0});
  EXPECT_GT(velocity.speed_mps, 0.0);
  EXPECT_GT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, SteersRightTowardsAPathOnItsRight) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity = follower.velocity_from({0.0, 0.1, 0.0});
  EXPECT_GT(velocity.speed_mps, 0.0);
  EXPECT_LT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, TurnsOnTheSpotRightToFaceAPathOnItsRight) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity = follower.velocity_from({0.0, 0.0, 1.6});
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_EQ(velocity.turn_radps, -PathFollower::kTurnRadps);
}

TEST(PathFollower, TurnsOnTheSpotToFaceAPathBehindIt) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity = follower.velocity_from({0.0, 0.0, kPi});
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_EQ(std::abs(velocity.turn_radps), PathFollower::kTurnRadps);
}

TEST(PathFollower, SlowsOnASharpTurn) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  // The path's 0.4 m point is 0.7 rad to its left: a 0.31 m turn radius.
  const Velocity velocity = follower.velocity_from({0.0, 0.0, -0.7});
  EXPECT_LT(velocity.speed_mps, PathFollower::kCruiseSpeedMps);
  EXPECT_GT(velocity.speed_mps, PathFollower::kMinTurningSpeedMps);
}

TEST(PathFollower, SlowsNearTheGoal) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  EXPECT_DOUBLE_EQ(follower.velocity_from({0.8, 0.0, 0.0}).speed_mps, 0.1);
  EXPECT_DOUBLE_EQ(follower.velocity_from({0.94, 0.0, 0.0}).speed_mps,
                   PathFollower::kMinApproachSpeedMps);
}

TEST(PathFollower, TurnsToTheGoalsHeadingOnceThere) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  const Velocity velocity = follower.velocity_from({0.97, 0.0, 0.0});
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_GT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, TurnsRightToTheGoalsHeadingOnceThere) {
  PathFollower follower;
  follower.follow(straight_path(1.0, -kPi / 2));
  const Velocity velocity = follower.velocity_from({0.97, 0.0, 0.0});
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_LT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, KeepsTurningToTheHeadingThoughItDriftsOffTheGoal) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  follower.velocity_from({0.97, 0.0, 0.0});
  const Velocity velocity = follower.velocity_from({0.90, 0.0, 0.5});
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_GT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, StopsOnceFacingTheGoalsHeading) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  EXPECT_EQ(follower.velocity_from({0.98, 0.0, kPi / 2 - 0.1}), Velocity{});
  EXPECT_TRUE(follower.is_stopped());
}

TEST(PathFollower, StopsForAnEmptyPath) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  follower.follow({});
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_EQ(follower.velocity_from({0.0, 0.0, 0.0}), Velocity{});
}

TEST(PathFollower, ReachesTheGoalOfAnLShapedPath) {
  PathFollower follower;
  follower.follow(l_shaped_path());
  const Pose2d end = drive(follower, {0.0, 0.0, 0.0}, 60.0);
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_LT(std::hypot(end.x_m - 1.0, end.y_m - 1.0),
            PathFollower::kGoalToleranceM);
  EXPECT_LT(heading_error_rad(end, kPi / 2),
            PathFollower::kGoalYawToleranceRad);
}

TEST(PathFollower, TurnsAroundThenReachesTheGoalOfAPathBehindIt) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  const Pose2d end = drive(follower, {0.0, 0.0, kPi}, 60.0);
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_LT(std::hypot(end.x_m - 1.0, end.y_m), PathFollower::kGoalToleranceM);
  EXPECT_LT(heading_error_rad(end, 0.0), PathFollower::kGoalYawToleranceRad);
}
