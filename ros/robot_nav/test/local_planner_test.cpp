#include "robot_nav/local_planner.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using robot_nav::DistanceField;
using robot_nav::LocalPlanner;
using robot_nav::Point2d;
using robot_nav::point_relative_to;
using robot_nav::Pose2d;
using robot_nav::Velocity;
using robot_nav::VelocityRamp;

namespace {

constexpr double kRobotRadiusM = 0.127;
constexpr double kCruiseSpeedMps = 0.2;
constexpr Velocity kCruising{0.2, 0.0};
const LocalPlanner kPlanner(kRobotRadiusM, 1.0);

// A box's outline, a point every 2 cm.
std::vector<Point2d> box(double x_m, double y_m, double size_m) {
  std::vector<Point2d> points;
  const double half = size_m / 2;
  for (double d = -half; d <= half + 1e-9; d += 0.02) {
    points.push_back({x_m - half, y_m + d});
    points.push_back({x_m + half, y_m + d});
    points.push_back({x_m + d, y_m - half});
    points.push_back({x_m + d, y_m + half});
  }
  return points;
}

// A wall along y at x_m, from -half_m to half_m.
std::vector<Point2d> wall_across(double x_m, double half_m) {
  std::vector<Point2d> points;
  for (double y = -half_m; y <= half_m + 1e-9; y += 0.02) {
    points.push_back({x_m, y});
  }
  return points;
}

std::vector<Point2d> wall_ahead(double x_m) { return wall_across(x_m, 1.0); }

// A wall along x at y_m, from x -0.5 to 1.5.
std::vector<Point2d> wall_along(double y_m) {
  std::vector<Point2d> points;
  for (double x = -0.5; x <= 1.5 + 1e-9; x += 0.02) {
    points.push_back({x, y_m});
  }
  return points;
}

// Pure pursuit's gentle bend left, which takes the robot from 12 cm off
// wall_along(0.247) to 6.3 cm, and points every 5 cm along it.
constexpr Velocity kBendingLeft{0.2, 0.15};
std::vector<Point2d> bend_left() {
  const double radius_m = kBendingLeft.speed_mps / kBendingLeft.turn_radps;
  std::vector<Point2d> points;
  for (double angle = 0.0; angle <= 0.3 + 1e-9; angle += 0.05 / radius_m) {
    points.push_back(
        {radius_m * std::sin(angle), radius_m * (1.0 - std::cos(angle))});
  }
  return points;
}

std::vector<Point2d> straight_ahead() {
  std::vector<Point2d> points;
  for (double x = 0.0; x <= 0.4 + 1e-9; x += 0.05) {
    points.push_back({x, 0.0});
  }
  return points;
}

// Drives choose's commands at the follower's 20 Hz, from robot toward target,
// all on the floor, seeing each of scans in turn: the nearest the robot's edge
// came to the first, the truth.
double nearest_while_going_round(Pose2d robot,
                                 const std::vector<std::vector<Point2d>>& scans,
                                 const Point2d& target, double seconds) {
  constexpr double kPeriodS = 0.05;
  VelocityRamp ramp;
  double nearest_m = std::numeric_limits<double>::infinity();
  for (int tick = 0; tick * kPeriodS < seconds; ++tick) {
    std::vector<Point2d> seen;
    for (const Point2d& p : scans[tick % scans.size()]) {
      seen.push_back(point_relative_to(robot, p));
    }
    const Velocity v =
        ramp.step_toward(kPlanner.choose(ramp.current(), std::nullopt, {},
                                         point_relative_to(robot, target), seen,
                                         kCruiseSpeedMps),
                         kPeriodS);
    robot.x_m += v.speed_mps * std::cos(robot.yaw_rad) * kPeriodS;
    robot.y_m += v.speed_mps * std::sin(robot.yaw_rad) * kPeriodS;
    robot.yaw_rad += v.turn_radps * kPeriodS;
    for (const Point2d& p : scans.front()) {
      nearest_m =
          std::min(nearest_m, std::hypot(p.x_m - robot.x_m, p.y_m - robot.y_m) -
                                  kRobotRadiusM);
    }
  }
  return nearest_m;
}

}  // namespace

TEST(LocalPlanner, KeepsPurePursuitsCommandWithNothingInTheWay) {
  const Velocity preferred{0.2, 0.3};
  EXPECT_EQ(kPlanner.choose(kCruising, preferred, {}, {1.0, 0.0}, {},
                            kCruiseSpeedMps),
            preferred);
}

// Cruising to a goal 10 cm ahead, with a wall 20 cm past it: it brakes for
// the goal, so its command goes through.
TEST(LocalPlanner, KeepsPurePursuitsCommandToAGoalShortOfAWall) {
  const std::vector<Point2d> wall = wall_ahead(0.1 + 0.2 + kRobotRadiusM);
  EXPECT_NE(kPlanner.choose(kCruising, kCruising, {}, {0.1, 0.0}, wall,
                            kCruiseSpeedMps),
            kCruising);
  EXPECT_EQ(kPlanner.choose(kCruising, kCruising, {}, {0.1, 0.0}, wall,
                            kCruiseSpeedMps, 0.1),
            kCruising);
}

// A corner's far wall: by there pure pursuit will have steered along the path.
TEST(LocalPlanner, ChecksPurePursuitsCommandAsFarAsItsLookahead) {
  const Velocity fast{0.4, 0.0};
  const std::vector<Point2d> wall = wall_ahead(0.4 + 0.2 + kRobotRadiusM);
  EXPECT_EQ(kPlanner.choose(fast, fast, {}, {0.4, 0.0}, wall, 0.4), fast);
  EXPECT_NE(kPlanner.choose(fast, fast, {}, {0.4, 0.0},
                            wall_ahead(0.4 + kRobotRadiusM), 0.4),
            fast);
}

TEST(LocalPlanner, KeepsPurePursuitsCommandPastAWallBeside) {
  std::vector<Point2d> wall;
  for (double x = -0.5; x <= 1.5; x += 0.02) {
    wall.push_back({x, 0.4});
  }
  const Velocity preferred{0.2, 0.0};
  EXPECT_EQ(kPlanner.choose(kCruising, preferred, {}, {1.0, 0.0}, wall,
                            kCruiseSpeedMps),
            preferred);
}

TEST(LocalPlanner, RefusesPurePursuitCuttingNearerAWallThanThePathGoes) {
  EXPECT_NE(kPlanner.choose(kCruising, kBendingLeft, straight_ahead(),
                            {1.0, 0.0}, wall_along(0.247), kCruiseSpeedMps),
            kBendingLeft);
}

TEST(LocalPlanner, KeepsPurePursuitsCommandWhereThePathRunsAsNearAWall) {
  EXPECT_EQ(kPlanner.choose(kCruising, kBendingLeft, bend_left(), {1.0, 0.3},
                            wall_along(0.247), kCruiseSpeedMps),
            kBendingLeft);
}

TEST(LocalPlanner, GivesABoxRoomGoingRoundWhereThereIsSpace) {
  const std::vector<Point2d> obstacle = box(0.6, 0.0, 0.3);
  for (const double start_y_m : {0.0, -0.1, -0.2, -0.31}) {
    EXPECT_GE(nearest_while_going_round({0.0, start_y_m, 0.0}, {obstacle},
                                        {1.2, 0.0}, 8.0),
              0.05)
        << "starting at y " << start_y_m;
  }
}

TEST(LocalPlanner, SteersRoundABoxAhead) {
  const std::vector<Point2d> obstacle = box(0.55, 0.0, 0.3);
  const Velocity chosen = kPlanner.choose(kCruising, kCruising, {}, {1.2, 0.0},
                                          obstacle, kCruiseSpeedMps);
  EXPECT_NE(chosen.turn_radps, 0.0);
  EXPECT_GE(kPlanner.clearance_m(kCruising, chosen, obstacle),
            LocalPlanner::kMarginM - LocalPlanner::kApproachSlackM - 1e-9);
}

TEST(LocalPlanner, WaitsFacingATargetBehindAWallWithNoWayRound) {
  const Velocity chosen =
      kPlanner.choose(kCruising, kCruising, {}, {1.0, 0.0},
                      wall_across(0.25, 2.0), kCruiseSpeedMps);
  EXPECT_EQ(chosen.speed_mps, 0.0);
}

TEST(LocalPlanner, TurnsOnTheSpotTowardATargetBesideAWall) {
  const Velocity chosen = kPlanner.choose({}, kCruising, {}, {0.0, 1.0},
                                          wall_ahead(0.2), kCruiseSpeedMps);
  EXPECT_GT(chosen.turn_radps, 0.0);
}

TEST(LocalPlanner, DrivesAwayFromSomethingAlreadyTooNear) {
  const Velocity preferred{0.2, 0.0};
  EXPECT_EQ(kPlanner.choose({}, preferred, {}, {1.0, 0.0}, {{-0.15, 0.0}},
                            kCruiseSpeedMps),
            preferred);
}

TEST(LocalPlanner, NeverDrivesNearerSomethingAlreadyTooNear) {
  const Velocity chosen = kPlanner.choose({}, kCruising, {}, {1.0, 0.0},
                                          {{0.15, 0.0}}, kCruiseSpeedMps);
  EXPECT_EQ(chosen.speed_mps, 0.0);
}

TEST(LocalPlanner, StaysUnderTheTopSpeedNearTheGoal) {
  const std::vector<Point2d> obstacle = box(0.55, 0.0, 0.3);
  const Velocity chosen = kPlanner.choose({0.05, 0.0}, Velocity{0.05, 0.0}, {},
                                          {0.9, 0.0}, obstacle, 0.05);
  EXPECT_LE(chosen.speed_mps, 0.05);
}

TEST(LocalPlanner,
     HeadsForTheTargetWhenThePathAheadIsBlockedButItsMoveIsClear) {
  const Velocity chosen =
      kPlanner.choose({}, std::nullopt, {}, {1.0, 0.0}, {}, kCruiseSpeedMps);
  EXPECT_GT(chosen.speed_mps, 0.0);
  EXPECT_NEAR(chosen.turn_radps, 0.0, 1e-9);
}

TEST(LocalPlanner, StartsRoundABoxEarlyOnceThePathAheadIsBlocked) {
  // A box 0.9 m ahead, which straight ahead wouldn't reach within the horizon.
  const Velocity chosen =
      kPlanner.choose(kCruising, std::nullopt, {}, {1.6, 0.0},
                      box(0.9, 0.0, 0.3), kCruiseSpeedMps);
  EXPECT_NE(chosen.turn_radps, 0.0);
}

TEST(DistanceField, IsAboutTheStraightLineInTheOpen) {
  const DistanceField field({}, {1.0, 0.0}, kRobotRadiusM, kRobotRadiusM + 0.1);
  EXPECT_NEAR(field.at({0.0, 0.0}), 1.0, 0.03);
}

TEST(DistanceField, CountsTheWayPastSomethingNearExtra) {
  const DistanceField open({}, {1.0, 0.0}, kRobotRadiusM, kRobotRadiusM + 0.1);
  const DistanceField near({{0.5, 0.2}}, {1.0, 0.0}, kRobotRadiusM,
                           kRobotRadiusM + 0.1);
  EXPECT_GT(near.at({0.0, 0.0}), open.at({0.0, 0.0}) + 0.02);
}

TEST(DistanceField, CountsDrivingNearSomethingExtraButNotInTheOpen) {
  const DistanceField field({{0.3, 0.2}}, {1.0, 0.0}, kRobotRadiusM,
                            kRobotRadiusM + 0.1);
  EXPECT_GT(field.extra_m({{0.3, 0.0, 0.0}}), 0.0);
  EXPECT_EQ(field.extra_m({{0.3, -0.3, 0.0}}), 0.0);
}

TEST(DistanceField, GoesRoundAnObstacle) {
  const DistanceField field(wall_across(0.5, 0.4), {1.0, 0.0}, kRobotRadiusM,
                            kRobotRadiusM + 0.1);
  EXPECT_GT(field.at({0.0, 0.0}), 1.2);
  EXPECT_TRUE(std::isfinite(field.at({0.0, 0.0})));
}

TEST(DistanceField, IsInfiniteWhereTheRobotCannotBe) {
  const DistanceField field({{0.5, 0.0}}, {1.0, 0.0}, kRobotRadiusM,
                            kRobotRadiusM + 0.1);
  EXPECT_FALSE(std::isfinite(field.at({0.5, 0.05})));
  EXPECT_FALSE(std::isfinite(field.at({5.0, 0.0})));  // off the grid
}

TEST(DistanceField, BringsAFarTargetOntoTheGrid) {
  const DistanceField field({}, {10.0, 0.0}, kRobotRadiusM,
                            kRobotRadiusM + 0.1);
  EXPECT_TRUE(std::isfinite(field.at({0.0, 0.0})));
}

TEST(DistanceField, PointsTheWayStraightAtATargetInTheOpen) {
  const DistanceField field({}, {1.0, 0.0}, kRobotRadiusM, kRobotRadiusM + 0.1);
  const auto way = field.way_rad({0.0, 0.0});
  ASSERT_TRUE(way.has_value());
  EXPECT_NEAR(std::remainder(*way, 2.0 * std::numbers::pi), 0.0, 0.3);
}

TEST(DistanceField, PointsTheWayRoundAWall) {
  // A wall from y -0.6 up to 0.3 at x 0.4: round its top end, to the left.
  std::vector<Point2d> wall;
  for (double y = -0.6; y <= 0.3 + 1e-9; y += 0.02) {
    wall.push_back({0.4, y});
  }
  const DistanceField field(wall, {1.0, 0.0}, kRobotRadiusM,
                            kRobotRadiusM + 0.1);
  const auto way = field.way_rad({0.0, 0.0});
  ASSERT_TRUE(way.has_value());
  EXPECT_GT(std::remainder(*way, 2.0 * std::numbers::pi), 0.3);
}

TEST(LocalPlanner, TurnsTowardTheWayOutWhenHemmedIn) {
  // 5.5 cm from a point ahead and to the left: no move straight ahead keeps
  // the margin from it, so it must turn away first rather than wait facing
  // the target.
  const Velocity chosen = kPlanner.choose({}, std::nullopt, {}, {1.0, -0.2},
                                          {{0.13, 0.127}}, kCruiseSpeedMps);
  EXPECT_NE(chosen, Velocity{});
}

TEST(LocalPlanner, SlidesPastSomethingInsideTheMarginBesideIt) {
  // As in the simulator: a point beside the robot, a little ahead, 1.5 cm
  // from its edge. Driving on, the gap shrinks 0.4 mm before it opens.
  const Velocity chosen =
      kPlanner.choose({}, Velocity{0.2, 0.05}, {}, {0.43, 0.02},
                      {{0.010, 0.142}}, kCruiseSpeedMps);
  EXPECT_GT(chosen.speed_mps, 0.0);
}

TEST(LocalPlanner, KeepsTheMarginTickAfterTickRoundABoxCorner) {
  const std::vector<Point2d> obstacle = box(0.6, 0.0, 0.3);
  for (const double start_y_m : {-0.31, -0.32, -0.34}) {
    EXPECT_GE(nearest_while_going_round({0.0, start_y_m, 0.0}, {obstacle},
                                        {1.2, 0.0}, 8.0),
              LocalPlanner::kMarginM - LocalPlanner::kApproachSlackM - 0.001)
        << "starting at y " << start_y_m;
  }
}

TEST(LocalPlanner, NeverCreepsInOnALidarThatJumps) {
  // As the simulator's at a box's corner: every other scan sees it 1 cm
  // further than it is. Each could let it a little nearer than the last.
  const std::vector<std::vector<Point2d>> scans{box(0.6, 0.0, 0.3),
                                                box(0.6, 0.0, 0.28)};
  for (const double start_y_m : {-0.31, -0.32, -0.34}) {
    EXPECT_GE(
        nearest_while_going_round({0.0, start_y_m, 0.0}, scans, {1.2, 0.0},
                                  8.0),
        LocalPlanner::kMarginM - LocalPlanner::kApproachSlackM - 0.01 - 0.001)
        << "starting at y " << start_y_m;
  }
}

TEST(LocalPlanner, DrivesOnFromJustOutsideTheMarginOfABoxCorner) {
  // As in the simulator: a box's corner ahead and to the left, 3.3 cm from
  // the robot's edge, and the target past the box. The robot's own cell lies
  // within the field's margin, which once made every move look like no
  // progress, so it stood still.
  const Point2d corner{0.03, 0.161};
  const Point2d along{0.969, 0.247};  // the box's near face, ahead
  const Point2d up{-0.247, 0.969};    // its side face, to the left
  std::vector<Point2d> obstacle;
  for (double d = 0.0; d <= 0.3 + 1e-9; d += 0.02) {
    obstacle.push_back(
        {corner.x_m + along.x_m * d, corner.y_m + along.y_m * d});
    obstacle.push_back({corner.x_m + up.x_m * d, corner.y_m + up.y_m * d});
  }
  const Velocity chosen = kPlanner.choose({}, std::nullopt, {}, {0.50, 0.25},
                                          obstacle, kCruiseSpeedMps);
  EXPECT_GT(chosen.speed_mps, 0.0);
}
