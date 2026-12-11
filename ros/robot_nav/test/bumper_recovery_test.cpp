#include "robot_nav/bumper_recovery.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using robot_nav::BumperRecovery;
using robot_nav::Pose2d;
using robot_nav::Velocity;

namespace {

constexpr double kPeriodS = 0.05;
constexpr double kRobotRadiusM = 0.127;
constexpr double kHitArcRadiusM =
    kRobotRadiusM + BumperRecovery::kHitPastBumperM;
constexpr Pose2d kHitPose{1.0, 2.0, std::numbers::pi / 2};
constexpr double kStepM = BumperRecovery::kBackUpSpeedMps * kPeriodS;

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
  BumperRecovery recovery(kRobotRadiusM);
  recovery.start(kHitPose, kHitPose);
  Pose2d robot = kHitPose;
  const Velocity command = drive(recovery, robot, 1);
  EXPECT_DOUBLE_EQ(command.speed_mps, -BumperRecovery::kBackUpSpeedMps);
  EXPECT_DOUBLE_EQ(command.turn_radps, 0.0);
  EXPECT_LT(robot.y_m, kHitPose.y_m);  // facing +y, so backing goes -y
}

TEST(BumperRecovery, StopsTwentyCentimetresBack) {
  BumperRecovery recovery(kRobotRadiusM);
  recovery.start(kHitPose, kHitPose);
  Pose2d robot = kHitPose;
  const Velocity command = drive(recovery, robot, 60);
  EXPECT_EQ(command, Velocity{});
  EXPECT_NEAR(distance_m(robot, kHitPose), BumperRecovery::kBackUpDistanceM,
              kStepM);
  EXPECT_TRUE(recovery.is_active());  // waiting for the Pico to clear
}

// Odometry is all it goes by: a map pose corrected mid-back-up can't end it.
TEST(BumperRecovery, MeasuresHowFarItsBackedByOdometry) {
  BumperRecovery recovery(kRobotRadiusM);
  const Pose2d by_odometry{-3.0, 0.5, std::numbers::pi / 2};
  recovery.start(kHitPose, by_odometry);
  Pose2d robot = by_odometry;
  drive(recovery, robot, 60);
  EXPECT_NEAR(distance_m(robot, by_odometry), BumperRecovery::kBackUpDistanceM,
              kStepM);
  const auto points = recovery.hit_points();
  EXPECT_NEAR(points[points.size() / 2].y_m, kHitPose.y_m + kHitArcRadiusM,
              1e-9);
}

TEST(BumperRecovery, StopsBackingUpAfterFourSecondsIfStuck) {
  BumperRecovery recovery(kRobotRadiusM);
  recovery.start(kHitPose, kHitPose);
  Velocity command{};
  for (int i = 0; i < 81; ++i) {
    command = recovery.velocity(kHitPose, kPeriodS);
  }
  EXPECT_EQ(command, Velocity{});
}

TEST(BumperRecovery, GivesUpIfThePicoStaysStopped) {
  BumperRecovery recovery(kRobotRadiusM);
  recovery.start(kHitPose, kHitPose);
  Pose2d robot = kHitPose;
  drive(recovery, robot, 60);
  EXPECT_FALSE(recovery.has_given_up());
  drive(recovery, robot, 41);
  EXPECT_TRUE(recovery.has_given_up());
  EXPECT_FALSE(recovery.is_active());
}

TEST(BumperRecovery, EndsWhenFinished) {
  BumperRecovery recovery(kRobotRadiusM);
  recovery.start(kHitPose, kHitPose);
  recovery.finish();
  EXPECT_FALSE(recovery.is_active());
  EXPECT_FALSE(recovery.has_given_up());
}

TEST(BumperRecovery, RemembersTheHitJustPastTheBumpersFront) {
  BumperRecovery recovery(kRobotRadiusM);
  recovery.start(kHitPose, kHitPose);
  const auto points = recovery.hit_points();
  ASSERT_EQ(points.size(), static_cast<size_t>(BumperRecovery::kHitArcPoints));
  const auto& middle = points[points.size() / 2];
  EXPECT_NEAR(middle.x_m, 1.0, 1e-9);
  EXPECT_NEAR(middle.y_m, 2.0 + kHitArcRadiusM, 1e-9);
  for (const auto& p : points) {
    EXPECT_NEAR(std::hypot(p.x_m - 1.0, p.y_m - 2.0), kHitArcRadiusM, 1e-9);
    EXPECT_GT(p.y_m, 2.0);  // all in front
  }
}
