#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/velocity_ramp.hpp"

namespace robot_nav {

// Under the local planner's 2.5 cm, so it trips only on something sudden.
inline constexpr double kSafetyMarginM = 0.01;
// How far apart it checks points along the command's arc.
inline constexpr double kArcCheckStepM = 0.01;

// Whether the robot would come within kSafetyMarginM of a point before it could
// stop. Points already nearer count only if it would get nearer still.
// reaction_s: from the scan to the command that stops for it.
inline bool must_stop(const std::vector<Point2d>& points,
                      const Velocity& command, double robot_radius_m,
                      double reaction_s) {
  if (command.speed_mps == 0.0) {
    return false;
  }
  const double speed_mps = std::abs(command.speed_mps);
  const double reach_m =
      speed_mps * reaction_s +
      speed_mps * speed_mps / (2.0 * VelocityRamp::kMaxAccelMps2);
  const double curvature = command.turn_radps / command.speed_mps;
  const double direction = command.speed_mps > 0.0 ? 1.0 : -1.0;
  const int steps = static_cast<int>(std::ceil(reach_m / kArcCheckStepM));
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
