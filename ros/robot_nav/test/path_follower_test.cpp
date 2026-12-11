#include "robot_nav/path_follower.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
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
constexpr double kCruiseSpeedMps = PathFollower::kCruiseSpeedMps;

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

// Drives a robot that moves lag_s late until it and the follower stop.
Pose2d drive(PathFollower& follower, Pose2d robot, double max_s,
             double lag_s = PathFollower::kDriveLagS, Velocity start = {}) {
  constexpr double kStepS = 0.01;
  const int steps_per_tick = static_cast<int>(std::lround(kPeriodS / kStepS));
  VelocityRamp ramp(start);
  std::deque<Velocity> in_flight(std::lround(lag_s / kStepS), start);
  for (int step = 0; step * kStepS < max_s; ++step) {
    if (step % steps_per_tick == 0) {
      const bool is_still = std::ranges::all_of(
          in_flight, [](const Velocity& v) { return v == Velocity{}; });
      if (follower.is_stopped() && ramp.current() == Velocity{} && is_still) {
        break;
      }
      ramp.step_toward(follower.velocity_from(robot, ramp.current().turn_radps,
                                              kCruiseSpeedMps),
                       kPeriodS);
    }
    in_flight.push_back(ramp.current());
    const Velocity moving = in_flight.front();
    in_flight.pop_front();
    robot.x_m += moving.speed_mps * std::cos(robot.yaw_rad) * kStepS;
    robot.y_m += moving.speed_mps * std::sin(robot.yaw_rad) * kStepS;
    robot.yaw_rad += moving.turn_radps * kStepS;
  }
  return robot;
}

double heading_error_rad(const Pose2d& robot, double yaw_rad) {
  return std::abs(robot_nav::wrapped_angle_rad(robot.yaw_rad - yaw_rad));
}

}  // namespace

TEST(PathFollower, StaysStoppedWithNoPath) {
  PathFollower follower;
  EXPECT_EQ(follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps),
            Velocity{});
  EXPECT_TRUE(follower.is_stopped());
}

TEST(PathFollower, DrivesAtCruiseSpeedAlongAStraightPath) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity =
      follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_DOUBLE_EQ(velocity.speed_mps, PathFollower::kCruiseSpeedMps);
  EXPECT_NEAR(velocity.turn_radps, 0.0, 1e-12);
}

TEST(PathFollower, SteersLeftTowardsAPathOnItsLeft) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity =
      follower.velocity_from({0.0, -0.1, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_GT(velocity.speed_mps, 0.0);
  EXPECT_GT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, SteersRightTowardsAPathOnItsRight) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity =
      follower.velocity_from({0.0, 0.1, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_GT(velocity.speed_mps, 0.0);
  EXPECT_LT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, TurnsOnTheSpotRightToFaceAPathOnItsRight) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity =
      follower.velocity_from({0.0, 0.0, 1.6}, 0.0, kCruiseSpeedMps);
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_EQ(velocity.turn_radps, -PathFollower::kSpotTurnRadps);
}

TEST(PathFollower, TurnsOnTheSpotToFaceAPathBehindIt) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  const Velocity velocity =
      follower.velocity_from({0.0, 0.0, kPi}, 0.0, kCruiseSpeedMps);
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_EQ(std::abs(velocity.turn_radps), PathFollower::kSpotTurnRadps);
}

TEST(PathFollower, SlowsOnASharpTurn) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  // The path's 0.4 m point is 0.7 rad to its left: a 0.31 m turn radius.
  const Velocity velocity =
      follower.velocity_from({0.0, 0.0, -0.7}, 0.0, kCruiseSpeedMps);
  EXPECT_LT(velocity.speed_mps, PathFollower::kCruiseSpeedMps);
  EXPECT_GT(velocity.speed_mps, PathFollower::kMinTurningSpeedMps);
}

TEST(PathFollower, KeepsCruisingNearTheGoalUntilItMustBrake) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  EXPECT_DOUBLE_EQ(
      follower.velocity_from({0.7, 0.0, 0.0}, 0.0, kCruiseSpeedMps).speed_mps,
      PathFollower::kCruiseSpeedMps);
}

TEST(PathFollower, BrakesSoItCanStopByTheGoal) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  for (const double distance_m : {0.06, 0.03, 0.015}) {
    const double speed_mps =
        follower
            .velocity_from({1.0 - distance_m, 0.0, 0.0}, 0.0, kCruiseSpeedMps)
            .speed_mps;
    EXPECT_LT(speed_mps, PathFollower::kCruiseSpeedMps) << distance_m;
    const double stopping_m =
        speed_mps * PathFollower::kDriveLagS +
        speed_mps * speed_mps / (2.0 * PathFollower::kBrakingMps2);
    EXPECT_NEAR(stopping_m, distance_m, 1e-9) << distance_m;
  }
}

TEST(PathFollower, TurnsToTheGoalsHeadingOnceThere) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  const Velocity velocity =
      follower.velocity_from({0.995, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_GT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, TurnsRightToTheGoalsHeadingOnceThere) {
  PathFollower follower;
  follower.follow(straight_path(1.0, -kPi / 2));
  const Velocity velocity =
      follower.velocity_from({0.995, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_LT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, KeepsDrivingWhileTheGoalIsStillAhead) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  EXPECT_GT(
      follower.velocity_from({0.985, 0.0, 0.0}, 0.0, kCruiseSpeedMps).speed_mps,
      0.0);
  EXPECT_TRUE(follower.is_driving());
}

TEST(PathFollower, ArrivesOncePastTheGoalToOneSide) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  const Velocity velocity =
      follower.velocity_from({1.01, 0.03, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_FALSE(follower.is_driving());
}

TEST(PathFollower, KeepsTurningToTheHeadingThoughTurningNudgesIt) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  follower.velocity_from({0.995, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  const Velocity velocity =
      follower.velocity_from({0.96, 0.0, 0.5}, 0.0, kCruiseSpeedMps);
  EXPECT_EQ(velocity.speed_mps, 0.0);
  EXPECT_GT(velocity.turn_radps, 0.0);
}

TEST(PathFollower, DrivesBackWhenItsPoseJumpsOffTheGoalWhileTurning) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  follower.velocity_from({0.995, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_GT(
      follower.velocity_from({0.90, 0.0, 0.3}, 0.0, kCruiseSpeedMps).speed_mps,
      0.0);
  EXPECT_TRUE(follower.is_driving());
}

TEST(PathFollower, StopsOnceFacingTheGoalsHeading) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  EXPECT_EQ(follower.velocity_from({0.995, 0.0, kPi / 2 - 0.01}, 0.0,
                                   kCruiseSpeedMps),
            Velocity{});
  EXPECT_TRUE(follower.is_stopped());
}

TEST(PathFollower, SlowsIntoTheGoalsHeading) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  const Velocity velocity =
      follower.velocity_from({0.995, 0.0, kPi / 2 - 0.1}, 0.0, kCruiseSpeedMps);
  EXPECT_GT(velocity.turn_radps, 0.0);
  EXPECT_LT(velocity.turn_radps, PathFollower::kMaxDrivingTurnRadps);
}

TEST(PathFollower, LandsOnTheGoalsHeadingFromAnyTurn) {
  for (const double start_error_rad : {0.03, 0.1, 0.3, 1.0, 3.0}) {
    PathFollower follower;
    follower.follow(straight_path(1.0, kPi / 2));
    const Pose2d end =
        drive(follower, {1.0, 0.0, kPi / 2 - start_error_rad}, 10.0);
    EXPECT_TRUE(follower.is_stopped());
    EXPECT_LT(heading_error_rad(end, kPi / 2), 0.021)
        << start_error_rad;  // 1.2 degrees
  }
}

// Already facing the goal's heading mid-turn, it brakes back onto it.
TEST(PathFollower, LandsOnTheGoalsHeadingArrivingMidTurn) {
  PathFollower follower;
  follower.follow(straight_path(1.0, kPi / 2));
  const Velocity turning{0.0, -PathFollower::kSpotTurnRadps};
  const double lag_turn_rad =
      PathFollower::kSpotTurnRadps * PathFollower::kDriveLagS;
  const Pose2d end = drive(follower, {1.0, 0.0, kPi / 2 + lag_turn_rad}, 10.0,
                           PathFollower::kDriveLagS, turning);
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_LT(heading_error_rad(end, kPi / 2), 0.02);
}

TEST(PathFollower, LandsNearTheGoalsHeadingThoughTheLagIsOff) {
  for (const double lag_s : {0.05, 0.07, 0.12}) {
    PathFollower follower;
    follower.follow(straight_path(1.0, kPi / 2));
    const Pose2d end = drive(follower, {1.0, 0.0, 0.0}, 10.0, lag_s);
    EXPECT_LT(heading_error_rad(end, kPi / 2), 0.03) << lag_s;
  }
}

TEST(PathFollower, TurnsNoFasterThanItsDrivingLimitNearTheGoal) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  // The goal 3 cm ahead and 1.5 cm left: a 3.75 cm turn radius.
  const Velocity velocity =
      follower.velocity_from({0.97, -0.015, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_GT(velocity.speed_mps, 0.0);
  EXPECT_NEAR(velocity.turn_radps, PathFollower::kMaxDrivingTurnRadps, 1e-9);
}

TEST(PathFollower, StopsForAnEmptyPath) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  follower.follow({});
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_EQ(follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps),
            Velocity{});
}

TEST(PathFollower, ReachesTheGoalOfAnLShapedPath) {
  PathFollower follower;
  follower.follow(l_shaped_path());
  const Pose2d end = drive(follower, {0.0, 0.0, 0.0}, 60.0);
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_LT(std::hypot(end.x_m - 1.0, end.y_m - 1.0),
            PathFollower::kArrivalDistanceM);
  EXPECT_LT(heading_error_rad(end, kPi / 2),
            PathFollower::kGoalYawToleranceRad);
}

TEST(PathFollower, TurnsAroundThenReachesTheGoalOfAPathBehindIt) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  const Pose2d end = drive(follower, {0.0, 0.0, kPi}, 60.0);
  EXPECT_TRUE(follower.is_stopped());
  EXPECT_LT(std::hypot(end.x_m - 1.0, end.y_m),
            PathFollower::kArrivalDistanceM);
  EXPECT_LT(heading_error_rad(end, 0.0), PathFollower::kGoalYawToleranceRad);
}

TEST(PathFollower, RollsOnToNearlyTheGoalAfterStopping) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  const Pose2d end = drive(follower, {0.0, 0.0, 0.0}, 60.0);
  EXPECT_LT(std::hypot(end.x_m - 1.0, end.y_m), 0.005);
}

TEST(PathFollower, GoesSlowerWithLessRoomBesideThePath) {
  EXPECT_DOUBLE_EQ(PathFollower::speed_for_clearance_mps(0.03),
                   PathFollower::kTightSpeedMps);
  EXPECT_DOUBLE_EQ(
      PathFollower::speed_for_clearance_mps(
          (PathFollower::kTightClearanceM + PathFollower::kOpenClearanceM) /
          2.0),
      (PathFollower::kTightSpeedMps + PathFollower::kCruiseSpeedMps) / 2.0);
  EXPECT_DOUBLE_EQ(PathFollower::speed_for_clearance_mps(
                       std::numeric_limits<double>::infinity()),
                   PathFollower::kCruiseSpeedMps);
}

TEST(PathFollower, KeepsCruisingWithinTheSpeedItsGiven) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  EXPECT_DOUBLE_EQ(follower.velocity_from({0.0, 0.0, 0.0}, 0.0, 0.25).speed_mps,
                   0.25);
}

TEST(PathFollower, SlowsOnASharpTurnInATightPlaceToo) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  EXPECT_LT(
      follower
          .velocity_from({0.0, 0.0, -0.7}, 0.0, PathFollower::kTightSpeedMps)
          .speed_mps,
      0.75 * PathFollower::kTightSpeedMps);
}

// robot.yaml's wheel limit and separation.
TEST(PathFollower, StaysWithinTheWheelsSpeedOnEveryBend) {
  for (double heading_rad = -0.78; heading_rad <= 0.78; heading_rad += 0.02) {
    PathFollower follower;
    follower.follow(straight_path(2.0));
    const Velocity v =
        follower.velocity_from({0.0, 0.0, heading_rad}, 0.0, kCruiseSpeedMps);
    EXPECT_LE(v.speed_mps + std::abs(v.turn_radps) * 0.0852, 0.463)
        << heading_rad;
  }
}

TEST(PathFollower, ApproachSpeedSlowsNearTheGoal) {
  PathFollower follower;
  follower.follow(straight_path(1.0));
  EXPECT_DOUBLE_EQ(follower.approach_speed_mps({0.0, 0.0, 0.0},
                                               PathFollower::kCruiseSpeedMps),
                   PathFollower::kCruiseSpeedMps);
  EXPECT_LT(follower.approach_speed_mps({0.95, 0.0, 0.0},
                                        PathFollower::kCruiseSpeedMps),
            PathFollower::kCruiseSpeedMps);
  EXPECT_DOUBLE_EQ(follower.approach_speed_mps({0.995, 0.0, 0.0},
                                               PathFollower::kCruiseSpeedMps),
                   PathFollower::kMinApproachSpeedMps);
}

TEST(PathFollower, TargetsThePathPastWhatBlocksIt) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  const auto blocked = [](const Pose2d& p) {
    return p.x_m > 0.3 && p.x_m < 0.9;
  };
  EXPECT_NEAR(follower.target_beyond({0.0, 0.0, 0.0}, 0.4, 1.0, blocked).x_m,
              0.9, 1e-9);
  const auto clear = [](const Pose2d&) { return false; };
  EXPECT_NEAR(follower.target_beyond({0.0, 0.0, 0.0}, 0.4, 1.0, clear).x_m, 0.4,
              1e-9);
}

TEST(PathFollower, TargetsThePathPastWhatBlocksItFromOffThePath) {
  // Going round, 0.6 m off the path: its nearest point is a lookahead away,
  // but before what blocks it.
  PathFollower follower;
  follower.follow(straight_path(2.0));
  follower.velocity_from({0.5, 0.6, 0.0}, 0.0, kCruiseSpeedMps);
  const auto blocked = [](const Pose2d& p) {
    return p.x_m > 0.6 && p.x_m < 0.9;
  };
  EXPECT_NEAR(follower.target_beyond({0.5, 0.6, 0.0}, 0.4, 1.0, blocked).x_m,
              0.9, 1e-9);
}

TEST(PathFollower, TargetsTheGoalWhenAllIsBlocked) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  const auto all = [](const Pose2d&) { return true; };
  EXPECT_NEAR(follower.target_beyond({0.0, 0.0, 0.0}, 0.4, 1.0, all).x_m, 2.0,
              1e-9);
}

TEST(PathFollower, SeesABlockOnlyWithinTheDistanceAhead) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  const auto far_block = [](const Pose2d& p) { return p.x_m > 1.5; };
  EXPECT_FALSE(follower.is_blocked_within({0.0, 0.0, 0.0}, 1.0, far_block));
  EXPECT_TRUE(follower.is_blocked_within({0.0, 0.0, 0.0}, 1.6, far_block));
}

TEST(PathFollower, SeesABlockOnTheWayToATargetOffThePath) {
  // Something between the robot, beside its path, and the target on it.
  const auto wall = [](const Pose2d& p) {
    return p.y_m > -0.15 && p.y_m < -0.05;
  };
  EXPECT_TRUE(
      PathFollower::is_blocked_toward({0.0, -0.3, 0.0}, {0.4, 0.0, 0.0}, wall));
  EXPECT_FALSE(
      PathFollower::is_blocked_toward({0.0, 0.0, 0.0}, {0.4, 0.0, 0.0}, wall));
}

TEST(PathFollower, CountsWhatsLeftFromTheClosestPointItHasPassed) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  follower.velocity_from({0.0, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  EXPECT_NEAR(follower.remaining_m({0.0, 0.0, 0.0}), 2.0, 1e-9);
  const Pose2d aside{0.0, 0.5, 0.0};
  follower.velocity_from(aside, 0.0, kCruiseSpeedMps);
  EXPECT_NEAR(follower.remaining_m(aside), 2.5, 1e-9);
  const Pose2d further{0.6, 0.3, 0.0};
  follower.velocity_from(further, 0.0, kCruiseSpeedMps);
  EXPECT_NEAR(follower.remaining_m(further), 0.3 + 1.4, 1e-9);
  // Never further back along the path, even beside an earlier point.
  const Pose2d back{0.2, 0.0, 0.0};
  follower.velocity_from(back, 0.0, kCruiseSpeedMps);
  EXPECT_NEAR(follower.remaining_m(back), 0.4 + 1.4, 1e-9);
}

TEST(PathFollower, GivesItsPointsFromTheClosestToTheDistanceAhead) {
  PathFollower follower;
  follower.follow(straight_path(2.0));
  follower.velocity_from({0.5, 0.0, 0.0}, 0.0, kCruiseSpeedMps);
  const auto points = follower.points_within({0.5, 0.0, 0.0}, 0.42);
  ASSERT_FALSE(points.empty());
  EXPECT_NEAR(points.front().x_m, 0.5, 1e-9);
  EXPECT_NEAR(points.back().x_m, 0.9, 1e-9);
}
