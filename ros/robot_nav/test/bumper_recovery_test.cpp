#include "robot_nav/bumper_recovery.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using robot_nav::BumperRecovery;
using robot_nav::Pose2d;
using robot_nav::Velocity;

namespace {

constexpr double kPeriodS = 0.05;
constexpr Pose2d kHitPose{1.0, 2.0, std::numbers::pi / 2};

// Moves the robot exactly as commanded, for the given periods.
Velocity drive(BumperRecovery& recovery, Pose2d& robot, int periods) {
  Velocity command{};
  for (int i = 0; i < periods; ++i) {
    command = recovery.velocity(robot, kPeriodS);
    robot.x_m += command.speed_mps * std::cos(robot.yaw_rad) * kPeriodS;
    robot.y_m += command.speed_mps * std::sin(robot.yaw_rad) * kPeriodS;
  }
  return command;
}

double distance_m(const Pose2d& a, const Pose2d& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
}

}  // namespace

TEST(BumperRecovery, BacksStraightUpSlowly) {
  BumperRecovery recovery;
  recovery.start(kHitPose);
  Pose2d robot = kHitPose;
  const Velocity command = drive(recovery, robot, 1);
  EXPECT_DOUBLE_EQ(command.speed_mps, -BumperRecovery::kBackUpSpeedMps);
  EXPECT_DOUBLE_EQ(command.turn_radps, 0.0);
  EXPECT_LT(robot.y_m, kHitPose.y_m);  // facing +y, so backing goes -y
}

TEST(BumperRecovery, StopsTenCentimetresBack) {
  BumperRecovery recovery;
  recovery.start(kHitPose);
  Pose2d robot = kHitPose;
  const Velocity command = drive(recovery, robot, 40);
  EXPECT_EQ(command, Velocity{});
  EXPECT_NEAR(distance_m(robot, kHitPose), BumperRecovery::kBackUpM, 0.005);
  EXPECT_TRUE(recovery.is_active());  // waiting for the Pico to clear
}

TEST(BumperRecovery, StopsBackingUpAfterThreeSecondsIfStuck) {
  BumperRecovery recovery;
  recovery.start(kHitPose);
  Velocity command{};
  for (int i = 0; i < 61; ++i) {
    command = recovery.velocity(kHitPose, kPeriodS);
  }
  EXPECT_EQ(command, Velocity{});
}

TEST(BumperRecovery, GivesUpIfThePicoStaysStopped) {
  BumperRecovery recovery;
  recovery.start(kHitPose);
  Pose2d robot = kHitPose;
  drive(recovery, robot, 40);
  EXPECT_FALSE(recovery.has_given_up());
  drive(recovery, robot, 41);
  EXPECT_TRUE(recovery.has_given_up());
  EXPECT_FALSE(recovery.is_active());
}

TEST(BumperRecovery, EndsWhenFinished) {
  BumperRecovery recovery;
  recovery.start(kHitPose);
  recovery.finish();
  EXPECT_FALSE(recovery.is_active());
  EXPECT_FALSE(recovery.has_given_up());
}

TEST(BumperRecovery, RemembersTheHitJustPastTheBumpersFront) {
  BumperRecovery recovery;
  recovery.start(kHitPose);
  const auto points = recovery.hit_points();
  ASSERT_EQ(points.size(), static_cast<size_t>(BumperRecovery::kHitPoints));
  const auto& middle = points[points.size() / 2];
  EXPECT_NEAR(middle.x_m, 1.0, 1e-9);
  EXPECT_NEAR(middle.y_m, 2.0 + BumperRecovery::kHitRadiusM, 1e-9);
  for (const auto& p : points) {
    EXPECT_NEAR(std::hypot(p.x_m - 1.0, p.y_m - 2.0), BumperRecovery::kHitRadiusM, 1e-9);
    EXPECT_GT(p.y_m, 2.0);  // all in front
  }
}
