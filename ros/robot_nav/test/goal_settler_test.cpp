#include "robot_nav/goal_settler.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using robot_nav::GoalSettler;
using robot_nav::Pose2d;
using robot_nav::Velocity;

namespace {

constexpr double kPeriodS = 0.05;
constexpr Pose2d kGoal{1.0, 2.0, std::numbers::pi / 2};

// Moves the robot exactly as commanded, for the given periods.
Velocity drive(GoalSettler& settler, Pose2d& robot, int periods) {
  Velocity command{};
  for (int i = 0; i < periods; ++i) {
    command = settler.velocity(robot, kPeriodS);
    robot.x_m += command.speed_mps * std::cos(robot.yaw_rad) * kPeriodS;
    robot.y_m += command.speed_mps * std::sin(robot.yaw_rad) * kPeriodS;
  }
  return command;
}

int periods_in(double seconds) {
  return static_cast<int>(std::round(seconds / kPeriodS));
}

// Facing the goal's heading, +y, this far past it.
Pose2d past_goal(double distance_m) {
  return {kGoal.x_m, kGoal.y_m + distance_m, kGoal.yaw_rad};
}

}  // namespace

TEST(GoalSettler, HoldsStillWhileLocalizationSettles) {
  GoalSettler settler;
  settler.start(kGoal);
  Pose2d robot = past_goal(0.03);
  EXPECT_EQ(drive(settler, robot, periods_in(GoalSettler::kSettleS) - 1),
            Velocity{});
  EXPECT_TRUE(settler.is_active());
}

TEST(GoalSettler, CreepsBackToAGoalBehind) {
  GoalSettler settler;
  settler.start(kGoal);
  Pose2d robot = past_goal(0.03);
  const Velocity command =
      drive(settler, robot, periods_in(GoalSettler::kSettleS) + 1);
  EXPECT_DOUBLE_EQ(command.speed_mps, -GoalSettler::kCreepSpeedMps);
  EXPECT_DOUBLE_EQ(command.turn_radps, 0.0);
}

TEST(GoalSettler, StopsShortOfTheGoalForTheDrivesLag) {
  GoalSettler settler;
  settler.start(kGoal);
  Pose2d robot = past_goal(-0.03);  // short of it: creeps forward
  drive(settler, robot, periods_in(GoalSettler::kSettleS + 1.0));
  EXPECT_FALSE(settler.is_active());
  EXPECT_NEAR(kGoal.y_m - robot.y_m, GoalSettler::kStopShortM,
              GoalSettler::kCreepSpeedMps * kPeriodS);
}

TEST(GoalSettler, StaysPutNearTheGoal) {
  GoalSettler settler;
  settler.start(kGoal);
  Pose2d robot = past_goal(0.008);
  EXPECT_EQ(drive(settler, robot, periods_in(GoalSettler::kSettleS) + 1),
            Velocity{});
  EXPECT_FALSE(settler.is_active());
}

TEST(GoalSettler, StaysPutBesideTheGoal) {
  GoalSettler settler;
  settler.start(kGoal);
  Pose2d robot{kGoal.x_m + 0.03, kGoal.y_m,
               kGoal.yaw_rad};  // only along its heading
  EXPECT_EQ(drive(settler, robot, periods_in(GoalSettler::kSettleS) + 1),
            Velocity{});
  EXPECT_FALSE(settler.is_active());
}

TEST(GoalSettler, StaysPutAfterAJumpTooFarToBeTheScans) {
  GoalSettler settler;
  settler.start(kGoal);
  Pose2d robot = past_goal(GoalSettler::kMaxCreepM + 0.01);
  EXPECT_EQ(drive(settler, robot, periods_in(GoalSettler::kSettleS) + 1),
            Velocity{});
  EXPECT_FALSE(settler.is_active());
}

TEST(GoalSettler, GivesUpIfTheWheelsDontTurn) {
  GoalSettler settler;
  settler.start(kGoal);
  const Pose2d robot = past_goal(0.03);
  Velocity command{};
  for (int i = 0;
       i < periods_in(GoalSettler::kSettleS + GoalSettler::kMaxCreepS) + 2;
       ++i) {
    command = settler.velocity(robot, kPeriodS);
  }
  EXPECT_EQ(command, Velocity{});
  EXPECT_FALSE(settler.is_active());
}

TEST(GoalSettler, FinishStopsIt) {
  GoalSettler settler;
  settler.start(kGoal);
  settler.finish();
  Pose2d robot = past_goal(0.03);
  EXPECT_EQ(drive(settler, robot, periods_in(GoalSettler::kSettleS) + 1),
            Velocity{});
  EXPECT_FALSE(settler.is_active());
}
