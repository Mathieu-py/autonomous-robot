#include "robot_nav/explorer.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

using robot_nav::Explorer;
using robot_nav::Frontier;
using robot_nav::Point2d;
using robot_nav::Pose2d;
using State = Explorer::State;

namespace {

constexpr double kMaxDistanceM = 8.0;
constexpr double kTimeBudgetS = 900.0;
constexpr Pose2d kStart{0.0, 0.0, 0.0};

// A frontier along x = goal_x + 0.5, with its goal at (goal_x, goal_y).
Frontier frontier_at(double goal_x, double goal_y, double cost) {
  Frontier frontier;
  for (int i = -3; i <= 3; ++i) {
    frontier.points.push_back({goal_x + 0.5, goal_y + 0.05 * i});
  }
  frontier.goal = Point2d{goal_x, goal_y};
  frontier.cost = cost;
  return frontier;
}

// Spun round, and on to exploring among frontiers.
Explorer exploring(const std::vector<Frontier>& frontiers) {
  Explorer explorer(kMaxDistanceM, kTimeBudgetS);
  explorer.start(kStart, 0.0);
  for (int i = 0; i < Explorer::kSpins; ++i) {
    explorer.on_result(true, frontiers, kStart, 10.0);
  }
  return explorer;
}

void expect_at(const std::optional<Pose2d>& goal, double x_m, double y_m) {
  ASSERT_TRUE(goal);
  EXPECT_NEAR(goal->x_m, x_m, 1e-9);
  EXPECT_NEAR(goal->y_m, y_m, 1e-9);
}

}  // namespace

TEST(Explorer, FirstTurnsRoundOnTheSpotAThirdAtATime) {
  Explorer explorer(kMaxDistanceM, kTimeBudgetS);
  const Pose2d first = explorer.start({1.0, 2.0, 0.5}, 0.0);
  EXPECT_EQ(explorer.state(), State::kSpinning);
  EXPECT_EQ(first.x_m, 1.0);
  EXPECT_EQ(first.y_m, 2.0);
  EXPECT_NEAR(first.yaw_rad, 0.5 + 2.0 * std::numbers::pi / 3.0, 1e-9);
  const std::optional<Pose2d> second = explorer.on_result(true, {}, {1.0, 2.0, 2.6}, 3.0);
  ASSERT_TRUE(second);
  EXPECT_NEAR(second->yaw_rad, 0.5 + 4.0 * std::numbers::pi / 3.0, 1e-9);
  explorer.on_result(true, {}, {1.0, 2.0, 4.7}, 6.0);
  EXPECT_EQ(explorer.state(), State::kSpinning);
  explorer.on_result(true, {}, {1.0, 2.0, 0.5}, 9.0);
  EXPECT_EQ(explorer.state(), State::kExploring);
}

TEST(Explorer, GoesToTheCheapestFrontierFacingOnFromTheRobot) {
  Explorer explorer(kMaxDistanceM, kTimeBudgetS);
  explorer.start(kStart, 0.0);
  explorer.on_result(true, {}, kStart, 3.0);
  explorer.on_result(true, {}, kStart, 6.0);
  const std::optional<Pose2d> goal = explorer.on_result(
      true, {frontier_at(3.0, 0.0, 3.5), frontier_at(0.0, 2.0, 2.2)}, kStart, 9.0);
  expect_at(goal, 0.0, 2.0);
  EXPECT_NEAR(goal->yaw_rad, std::numbers::pi / 2.0, 1e-9);
}

TEST(Explorer, KeepsItsGoalWhileItsFrontierIsThere) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::optional<Pose2d> change = explorer.on_map(
      {frontier_at(2.0, 0.0, 1.5), frontier_at(0.0, 1.0, 1.0)}, {0.5, 0.0, 0.0}, true, 20.0);
  EXPECT_FALSE(change);
}

TEST(Explorer, DrivesRightToTheGoalWhileItsFrontierIsThere) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::vector<Frontier> frontiers{frontier_at(2.0, 0.0, 0.1), frontier_at(0.0, 3.0, 3.0)};
  EXPECT_FALSE(explorer.on_map(frontiers, {1.9, 0.0, 0.0}, true, 20.0));
  // Reached, and the frontier's still there: on to the next, and not back.
  expect_at(explorer.on_result(true, frontiers, {2.0, 0.0, 0.0}, 21.0), 0.0, 3.0);
  ASSERT_EQ(explorer.tried().size(), 1u);
  EXPECT_NEAR(explorer.tried()[0].x_m, 2.0, 1e-9);
}

TEST(Explorer, ChoosesAgainWhenItsFrontierGoes) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  expect_at(explorer.on_map({frontier_at(0.0, 3.0, 3.0)}, {0.5, 0.0, 0.0}, true, 20.0), 0.0, 3.0);
}

TEST(Explorer, ChoosesAgainWhenTheMapShutsItsGoalOffWithoutCountingItTried) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::vector<Frontier> frontiers{frontier_at(2.0, 0.0, 2.0)};
  expect_at(explorer.on_map(frontiers, {0.5, 0.0, 0.0}, false, 20.0), 2.0, 0.0);
}

TEST(Explorer, TriesEachPlaceOnce) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  // Dropped by the follower; the same frontier's goal, a little moved, and another.
  const std::vector<Frontier> frontiers{frontier_at(2.2, 0.1, 1.0), frontier_at(0.0, 3.0, 3.0)};
  expect_at(explorer.on_result(false, frontiers, {0.5, 0.0, 0.0}, 20.0), 0.0, 3.0);
}

TEST(Explorer, CountsAGoalAtTheRobotAsTried) {
  Explorer explorer = exploring({});
  const std::vector<Frontier> frontiers{frontier_at(0.1, 0.0, 0.0), frontier_at(0.0, 3.0, 3.0)};
  expect_at(explorer.on_map(frontiers, kStart, true, 20.0), 0.0, 3.0);
}

TEST(Explorer, LeavesFrontiersTooFarFromTheStart) {
  Explorer explorer = exploring({});
  const std::vector<Frontier> frontiers{frontier_at(9.0, 0.0, 9.0)};
  EXPECT_FALSE(explorer.on_map(frontiers, kStart, true, 20.0));
}

TEST(Explorer, GoesBackAfterTwoMapsInARowWithNothingLeft) {
  Explorer explorer = exploring({});
  EXPECT_FALSE(explorer.on_map({}, {2.0, 1.0, 0.0}, true, 20.0));
  EXPECT_EQ(explorer.state(), State::kExploring);
  const std::optional<Pose2d> back = explorer.on_map({}, {2.0, 1.0, 0.0}, true, 22.0);
  EXPECT_EQ(explorer.state(), State::kReturning);
  expect_at(back, kStart.x_m, kStart.y_m);
  EXPECT_EQ(back->yaw_rad, kStart.yaw_rad);
}

TEST(Explorer, GoesBackWhenOutOfTime) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::optional<Pose2d> back =
      explorer.on_map({frontier_at(2.0, 0.0, 1.0)}, {1.0, 0.0, 0.0}, true, kTimeBudgetS + 1.0);
  EXPECT_EQ(explorer.state(), State::kReturning);
  expect_at(back, kStart.x_m, kStart.y_m);
}

TEST(Explorer, IsDoneOnceBack) {
  Explorer explorer = exploring({});
  explorer.on_map({}, {2.0, 1.0, 0.0}, true, 20.0);
  explorer.on_map({}, {2.0, 1.0, 0.0}, true, 22.0);
  EXPECT_FALSE(explorer.on_result(true, {}, kStart, 40.0));
  EXPECT_EQ(explorer.state(), State::kDone);
  EXPECT_TRUE(explorer.has_returned());
}

TEST(Explorer, TriesGoingBackAgainOnTheNextMapAfterADrop) {
  Explorer explorer = exploring({});
  explorer.on_map({}, {2.0, 1.0, 0.0}, true, 20.0);
  explorer.on_map({}, {2.0, 1.0, 0.0}, true, 22.0);  // going back from here
  for (double now_s = 24.0; now_s < 22.0 + Explorer::kReturnS; now_s += 2.0) {
    EXPECT_FALSE(explorer.on_result(false, {}, {1.0, 0.5, 0.0}, now_s));
    expect_at(explorer.on_map({}, {1.0, 0.5, 0.0}, true, now_s), kStart.x_m, kStart.y_m);
  }
  EXPECT_EQ(explorer.state(), State::kReturning);
}

TEST(Explorer, GivesUpGoingBackAfterAMinute) {
  Explorer explorer = exploring({});
  explorer.on_map({}, {2.0, 1.0, 0.0}, true, 20.0);
  explorer.on_map({}, {2.0, 1.0, 0.0}, true, 22.0);
  explorer.on_result(false, {}, {1.0, 0.5, 0.0}, 22.0 + Explorer::kReturnS);
  EXPECT_EQ(explorer.state(), State::kDone);
  EXPECT_FALSE(explorer.has_returned());
}

TEST(Explorer, ChoosesNothingOnceStopped) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  explorer.stop();
  EXPECT_EQ(explorer.state(), State::kIdle);
  EXPECT_FALSE(explorer.on_map({frontier_at(0.0, 3.0, 3.0)}, kStart, false, 20.0));
}
