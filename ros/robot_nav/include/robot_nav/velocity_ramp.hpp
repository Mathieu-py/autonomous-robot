#pragma once

#include <algorithm>

namespace robot_nav {

struct Velocity {
  double speed_mps = 0.0;
  double turn_radps = 0.0;
  bool operator==(const Velocity&) const = default;
};

// Driving on at speed_mps for lag_s, then braking at braking_mps2.
constexpr double stopping_distance_m(double speed_mps, double lag_s,
                                     double braking_mps2) {
  return speed_mps * lag_s + speed_mps * speed_mps / (2.0 * braking_mps2);
}

class VelocityRamp {
 public:
  // Inside robot.yaml's wheel limit: 0.5 + 4.0 x 0.085 = 0.84 <= 1.05 m/s^2.
  static constexpr double kMaxAccelMps2 = 0.5;
  static constexpr double kMaxTurnAccelRadps2 = 4.0;

  VelocityRamp() = default;
  explicit VelocityRamp(const Velocity& start) : current_(start) {}

  Velocity step_toward(Velocity target, double period_s) {
    current_.speed_mps = moved_toward(current_.speed_mps, target.speed_mps,
                                      kMaxAccelMps2 * period_s);
    current_.turn_radps = moved_toward(current_.turn_radps, target.turn_radps,
                                       kMaxTurnAccelRadps2 * period_s);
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
