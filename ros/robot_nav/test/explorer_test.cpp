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
constexpr Pose2d kStartPose{0.0, 0.0, 0.0};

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

// On its way to the cheapest of frontiers.
Explorer exploring(const std::vector<Frontier>& frontiers) {
  Explorer explorer(kMaxDistanceM, kTimeBudgetS);
  explorer.start(kStartPose, 0.0);
  if (!frontiers.empty()) {
    explorer.on_map(frontiers, kStartPose, true, 10.0);
  }
  return explorer;
}

// Nothing left, and on its way back.
Explorer going_back() {
  Explorer explorer = exploring({});
  for (int i = 0; i < Explorer::kEmptyMapsBeforeReturn; ++i) {
    explorer.on_map({}, {2.0, 1.0, 0.0}, true, 20.0 + i);
  }
  return explorer;
}

void expect_at(const std::optional<Pose2d>& goal, double x_m, double y_m) {
  ASSERT_TRUE(goal);
  EXPECT_NEAR(goal->x_m, x_m, 1e-9);
  EXPECT_NEAR(goal->y_m, y_m, 1e-9);
}

}  // namespace

TEST(Explorer, GoesToTheCheapestFrontierFacingOnFromTheRobot) {
  Explorer explorer(kMaxDistanceM, kTimeBudgetS);
  explorer.start(kStartPose, 0.0);
  const std::optional<Pose2d> goal =
      explorer.on_map({frontier_at(3.0, 0.0, 3.5), frontier_at(0.0, 2.0, 2.2)},
                      kStartPose, true, 1.0);
  expect_at(goal, 0.0, 2.0);
  EXPECT_NEAR(goal->yaw_rad, std::numbers::pi / 2.0, 1e-9);
}

TEST(Explorer, KeepsItsGoalWhileItsFrontierIsThere) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::optional<Pose2d> change =
      explorer.on_map({frontier_at(2.0, 0.0, 1.5), frontier_at(0.0, 1.0, 1.0)},
                      {0.5, 0.0, 0.0}, true, 20.0);
  EXPECT_FALSE(change);
}

TEST(Explorer, DrivesOnFromItsGoalWithoutWaitingForTheFollower) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::vector<Frontier> frontiers{frontier_at(2.0, 0.0, 0.1),
                                        frontier_at(0.0, 3.0, 3.0)};
  EXPECT_FALSE(explorer.on_map(frontiers, {1.7, 0.0, 0.0}, true, 20.0));
  EXPECT_TRUE(explorer.tried().empty());
  // There, and the frontier's still there: the next map looks past it.
  EXPECT_FALSE(explorer.on_map(frontiers, {1.9, 0.0, 0.0}, true, 21.0));
  ASSERT_EQ(explorer.tried().size(), 1u);
  EXPECT_NEAR(explorer.tried()[0].x_m, 2.0, 1e-9);
  const std::vector<Frontier> past_it{frontier_at(2.0, 0.6, 0.6),
                                      frontier_at(0.0, 3.0, 3.0)};
  expect_at(explorer.on_map(past_it, {2.0, 0.0, 0.0}, true, 22.0), 2.0, 0.6);
}

TEST(Explorer, CountsAGoalTheFollowerReachesOrDropsAsTried) {
  for (const bool has_arrived : {true, false}) {
    Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
    explorer.on_result(has_arrived, 21.0);
    ASSERT_EQ(explorer.tried().size(), 1u);
    EXPECT_NEAR(explorer.tried()[0].x_m, 2.0, 1e-9);
    // The same frontier's goal, a little moved, and another.
    const std::vector<Frontier> frontiers{frontier_at(2.2, 0.1, 1.0),
                                          frontier_at(0.0, 3.0, 3.0)};
    expect_at(explorer.on_map(frontiers, {1.0, 0.0, 0.0}, true, 22.0), 0.0,
              3.0);
  }
}

TEST(Explorer, LeavesAGoalOnceOnlyFrontiersItCantSeeAreNearIt) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  Frontier behind_a_wall = frontier_at(2.0, 0.0, 2.0);
  behind_a_wall.goal.reset();
  expect_at(explorer.on_map({behind_a_wall, frontier_at(0.0, 3.0, 3.0)},
                            {0.5, 0.0, 0.0}, true, 20.0),
            0.0, 3.0);
}

TEST(Explorer, ChoosesAgainWhenItsFrontierGoes) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  expect_at(explorer.on_map({frontier_at(0.0, 3.0, 3.0)}, {0.5, 0.0, 0.0}, true,
                            20.0),
            0.0, 3.0);
}

TEST(Explorer, ChoosesAgainWhenTheMapShutsItsGoalOffWithoutCountingItTried) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::vector<Frontier> frontiers{frontier_at(2.0, 0.0, 2.0)};
  expect_at(explorer.on_map(frontiers, {0.5, 0.0, 0.0}, false, 20.0), 2.0, 0.0);
}

// Not off to the other, to come back for the rest of this one later.
TEST(Explorer, WaitsForTheNextMapToLookFurtherAlongAFrontierHere) {
  Explorer explorer = exploring({});
  const std::vector<Frontier> frontiers{frontier_at(0.1, 0.0, 0.0),
                                        frontier_at(0.0, 3.0, 3.0)};
  EXPECT_FALSE(explorer.on_map(frontiers, kStartPose, true, 20.0));
  ASSERT_EQ(explorer.tried().size(), 1u);
  const std::vector<Frontier> past_it{frontier_at(0.1, 0.6, 0.6),
                                      frontier_at(0.0, 3.0, 3.0)};
  expect_at(explorer.on_map(past_it, kStartPose, true, 21.0), 0.1, 0.6);
}

TEST(Explorer, LeavesFrontiersTooFarFromTheStart) {
  Explorer explorer = exploring({});
  const std::vector<Frontier> frontiers{frontier_at(9.0, 0.0, 9.0)};
  EXPECT_FALSE(explorer.on_map(frontiers, kStartPose, true, 20.0));
}

TEST(Explorer, GoesBackAfterAFewMapsInARowWithNothingLeft) {
  Explorer explorer = exploring({});
  for (int i = 1; i < Explorer::kEmptyMapsBeforeReturn; ++i) {
    EXPECT_FALSE(explorer.on_map({}, {2.0, 1.0, 0.0}, true, 20.0));
    EXPECT_EQ(explorer.state(), State::kExploring);
  }
  const std::optional<Pose2d> back =
      explorer.on_map({}, {2.0, 1.0, 0.0}, true, 22.0);
  EXPECT_EQ(explorer.state(), State::kReturning);
  expect_at(back, kStartPose.x_m, kStartPose.y_m);
  EXPECT_EQ(back->yaw_rad, kStartPose.yaw_rad);
}

TEST(Explorer, GoesBackWhenOutOfTime) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  const std::optional<Pose2d> back = explorer.on_map(
      {frontier_at(2.0, 0.0, 1.0)}, {1.0, 0.0, 0.0}, true, kTimeBudgetS + 1.0);
  EXPECT_EQ(explorer.state(), State::kReturning);
  expect_at(back, kStartPose.x_m, kStartPose.y_m);
}

TEST(Explorer, IsDoneOnceBack) {
  Explorer explorer = going_back();
  explorer.on_result(true, 40.0);
  EXPECT_EQ(explorer.state(), State::kDone);
  EXPECT_TRUE(explorer.has_returned());
}

TEST(Explorer, TriesGoingBackAgainOnEachMapForAMinuteFromTheFirstDrop) {
  Explorer explorer = going_back();
  const double first_drop_s = 200.0;  // long after it set off
  for (double now_s = first_drop_s;
       now_s < first_drop_s + Explorer::kReturnRetryTimeS; now_s += 2.0) {
    explorer.on_result(false, now_s);
    EXPECT_EQ(explorer.state(), State::kReturning);
    expect_at(explorer.on_map({}, {1.0, 0.5, 0.0}, true, now_s), kStartPose.x_m,
              kStartPose.y_m);
  }
  explorer.on_result(false, first_drop_s + Explorer::kReturnRetryTimeS);
  EXPECT_EQ(explorer.state(), State::kDone);
  EXPECT_FALSE(explorer.has_returned());
}

// A person in the way, and another further on.
TEST(Explorer, HasAnotherMinuteOnceItGetsOnGoingBack) {
  Explorer explorer = going_back();
  explorer.on_result(false, 100.0);
  explorer.on_map({}, {1.0, 0.5, 0.0}, true, 101.0);
  explorer.on_result(false, 100.0 + Explorer::kReturnRetryTimeS + 5.0);
  EXPECT_EQ(explorer.state(), State::kReturning);
}

TEST(Explorer, ChoosesNothingOnceStopped) {
  Explorer explorer = exploring({frontier_at(2.0, 0.0, 2.0)});
  explorer.stop();
  EXPECT_EQ(explorer.state(), State::kIdle);
  EXPECT_FALSE(
      explorer.on_map({frontier_at(0.0, 3.0, 3.0)}, kStartPose, false, 20.0));
}
