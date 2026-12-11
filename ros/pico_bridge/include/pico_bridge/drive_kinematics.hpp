#pragma once

#include <numbers>
#include <stdexcept>
#include <string>

namespace pico_bridge {

struct DriveGeometry {
  double wheel_diameter_m;
  double wheel_separation_m;
};

// As in /cmd_vel: turn rate counterclockwise positive.
struct Velocity {
  double speed_mps;
  double turn_radps;
};

// Forward positive on both wheels.
struct WheelPair {
  double left;
  double right;
};

// In the Pico's order.
struct MotorPair {
  double first;
  double second;
};

inline WheelPair wheel_rps_from(const Velocity& velocity,
                                const DriveGeometry& geometry) {
  const double half_track = geometry.wheel_separation_m / 2.0;
  const double metres_per_rev = std::numbers::pi * geometry.wheel_diameter_m;
  return {
      (velocity.speed_mps - velocity.turn_radps * half_track) / metres_per_rev,
      (velocity.speed_mps + velocity.turn_radps * half_track) / metres_per_rev};
}

inline bool is_first_motor(const std::string& motor) {
  if (motor != "first" && motor != "second") {
    throw std::invalid_argument("A motor is first or second, not " + motor);
  }
  return motor == "first";
}

// Which Pico motor turns each wheel, and whether it runs backwards.
struct MotorMapping {
  bool is_left_first_motor;
  bool is_left_reversed;
  bool is_right_reversed;

  MotorPair to_motors(const WheelPair& wheels) const {
    const double left = wheels.left * sign(is_left_reversed);
    const double right = wheels.right * sign(is_right_reversed);
    return is_left_first_motor ? MotorPair{left, right}
                               : MotorPair{right, left};
  }

  WheelPair to_wheels(const MotorPair& motors) const {
    const WheelPair wheels = is_left_first_motor
                                 ? WheelPair{motors.first, motors.second}
                                 : WheelPair{motors.second, motors.first};
    return {wheels.left * sign(is_left_reversed),
            wheels.right * sign(is_right_reversed)};
  }

 private:
  static double sign(bool is_reversed) { return is_reversed ? -1.0 : 1.0; }
};

}  // namespace pico_bridge
