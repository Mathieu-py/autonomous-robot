#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/velocity_ramp.hpp"

// The last guard before the wheels: whether a command would bring the robot's
// circle within kSafetyMarginM of a point the LiDAR sees before it could stop,
// driving on for the reaction time, then braking at the ramp's deceleration.
// Points already that near count if it would get any nearer, so it can't creep
// in a little at a time, and turning on the spot never moves the circle. No
// ROS.
namespace robot_nav {

// Under the local planner's 2.5 cm, so it trips only on the sudden: a hand.
constexpr double kSafetyMarginM = 0.01;

// Points in base_link: x ahead, y to the left. reaction_s: from the scan to
// the command that stops for it.
inline bool must_stop(const std::vector<Point2d>& points,
                      const Velocity& command, double robot_radius_m,
                      double reaction_s) {
  if (command.speed_mps == 0.0) {
    return false;
  }
  const double speed_mps = std::abs(command.speed_mps);
  const double reach_m =
      speed_mps * reaction_s +
      speed_mps * speed_mps / (2.0 * VelocityRamp::kAccelMps2);
  // Along the command's arc, every centimetre, backward when reversing.
  const double curvature = command.turn_radps / command.speed_mps;
  const double direction = command.speed_mps > 0.0 ? 1.0 : -1.0;
  const int steps = static_cast<int>(std::ceil(reach_m / 0.01));
  for (int i = 1; i <= steps; ++i) {
    const double s = direction * reach_m * i / steps;
    const double heading = curvature * s;
    const Point2d centre = std::abs(curvature) < 1e-9
                               ? Point2d{s, 0.0}
                               : Point2d{std::sin(heading) / curvature,
                                         (1.0 - std::cos(heading)) / curvature};
    for (const Point2d& p : points) {
      const double now_m = std::hypot(p.x_m, p.y_m);
      const double then_m = std::hypot(p.x_m - centre.x_m, p.y_m - centre.y_m);
      if (then_m < std::min(robot_radius_m + kSafetyMarginM, now_m)) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace robot_nav
