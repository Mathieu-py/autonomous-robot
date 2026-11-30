#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "robot_nav/velocity_ramp.hpp"

// Whether the LiDAR sees something in the deck's way, straight ahead, within
// the distance it needs to stop from its speed: our stack's only guard
// against what isn't on the saved map. No ROS.
namespace robot_nav {

struct Point2d {
  double x_m;
  double y_m;
};

// From a scan up to 0.1 s old, acted on within a 0.05 s control period.
constexpr double kStopReactionS = 0.15;
constexpr double kStopMarginM = 0.05;

// Points in base_link: x ahead, y to the left.
inline bool is_in_the_way(const std::vector<Point2d>& points, double speed_mps,
                          double robot_radius_m) {
  const double stopping_m =
      speed_mps * kStopReactionS +
      speed_mps * speed_mps / (2.0 * VelocityRamp::kAccelMps2);
  const double reach_m = robot_radius_m + stopping_m + kStopMarginM;
  return std::any_of(points.begin(), points.end(), [&](const Point2d& p) {
    return p.x_m > 0.0 && p.x_m < reach_m && std::abs(p.y_m) < robot_radius_m;
  });
}

}  // namespace robot_nav
