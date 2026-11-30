#include "robot_nav/scan_stop.hpp"

#include <gtest/gtest.h>

#include <vector>

using robot_nav::is_in_the_way;
using robot_nav::Point2d;

namespace {
constexpr double kRobotRadiusM = 0.12;
constexpr double kCruiseSpeedMps = 0.2;
}  // namespace

TEST(ScanStop, StopsForSomethingStraightAhead) {
  EXPECT_TRUE(is_in_the_way({{0.20, 0.0}}, kCruiseSpeedMps, kRobotRadiusM));
}

TEST(ScanStop, PassesSomethingBesideItsPath) {
  EXPECT_FALSE(is_in_the_way({{0.20, 0.13}, {0.20, -0.13}}, kCruiseSpeedMps,
                             kRobotRadiusM));
}

TEST(ScanStop, IgnoresSomethingBehind) {
  EXPECT_FALSE(is_in_the_way({{-0.20, 0.0}}, kCruiseSpeedMps, kRobotRadiusM));
}

TEST(ScanStop, LooksFurtherAheadWhenFaster) {
  // At 0.05 m/s it needs 0.18 m from its centre; at 0.2 m/s, 0.24 m.
  const std::vector<Point2d> wall_ahead{{0.21, 0.0}};
  EXPECT_FALSE(is_in_the_way(wall_ahead, 0.05, kRobotRadiusM));
  EXPECT_TRUE(is_in_the_way(wall_ahead, kCruiseSpeedMps, kRobotRadiusM));
}
