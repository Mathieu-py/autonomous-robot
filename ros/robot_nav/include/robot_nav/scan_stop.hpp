#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/velocity_ramp.hpp"

// Whether the LiDAR sees something in the deck's way, straight ahead, within
// the distance it needs to stop from its speed: our stack's only guard
// against what isn't on the saved map. No ROS.
namespace robot_nav {

constexpr double kStopMarginM = 0.05;

// A ray's end in base_link, from the LiDAR's pose on the robot and the ray's
// angle in the LiDAR's frame.
inline Point2d point_in_base(const Pose2d& laser, double range_m,
                             double angle_rad) {
  const double base_angle_rad = laser.yaw_rad + angle_rad;
  return {laser.x_m + range_m * std::cos(base_angle_rad),
          laser.y_m + range_m * std::sin(base_angle_rad)};
}

// Points in base_link: x ahead, y to the left. reaction_s: from the scan to
// the command that stops for it.
inline bool is_in_the_way(const std::vector<Point2d>& points, double speed_mps,
                          double robot_radius_m, double reaction_s) {
  const double stopping_m =
      speed_mps * reaction_s +
      speed_mps * speed_mps / (2.0 * VelocityRamp::kAccelMps2);
  const double reach_m = robot_radius_m + stopping_m + kStopMarginM;
  return std::any_of(points.begin(), points.end(), [&](const Point2d& p) {
    return p.x_m > 0.0 && p.x_m < reach_m && std::abs(p.y_m) < robot_radius_m;
  });
}

}  // namespace robot_nav
