#pragma once

#include <algorithm>

// Velocity commands moved toward their target no faster than the acceleration
// limits, as nav2.yaml's velocity smoother. Inside robot.yaml's wheel limits:
// 0.5 + 2.0 x 0.085 = 0.67 <= 1.05 m/s^2. No ROS.
namespace robot_nav {

struct Velocity {
  double speed_mps = 0.0;
  double turn_radps = 0.0;
  bool operator==(const Velocity&) const = default;
};

class VelocityRamp {
 public:
  static constexpr double kAccelMps2 = 0.5;
  static constexpr double kTurnAccelRadps2 = 2.0;

  VelocityRamp() = default;
  explicit VelocityRamp(const Velocity& start) : current_(start) {}

  Velocity step_toward(Velocity target, double period_s) {
    current_.speed_mps = moved_toward(current_.speed_mps, target.speed_mps,
                                      kAccelMps2 * period_s);
    current_.turn_radps = moved_toward(current_.turn_radps, target.turn_radps,
                                       kTurnAccelRadps2 * period_s);
    return current_;
  }

  const Velocity& current() const { return current_; }

 private:
  static double moved_toward(double from, double to, double max_step) {
    return from + std::clamp(to - from, -max_step, max_step);
  }

  Velocity current_;
};

}  // namespace robot_nav
