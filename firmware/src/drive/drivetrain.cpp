#include "drive/drivetrain.h"

#include <algorithm>
#include <cmath>

namespace {

// About 0.1 m/s: slow enough to back gently off what the bumper touches.
constexpr float kBackingAwayMaxRps = 0.5f;

// Both wheels scaled together, so a curve keeps its shape.
Target slowed_for_backing_away(const Target& target) {
  const float fastest =
      std::max(std::fabs(target.first), std::fabs(target.second));
  const float scale = std::min(1.0f, kBackingAwayMaxRps / fastest);
  return {.is_open_loop_power = false,
          .first = target.first * scale,
          .second = target.second * scale};
}

}  // namespace

PeriodReport Drivetrain::run_period(const Target& target,
                                    const Readings& readings,
                                    float period_seconds) {
  first_.measure(readings.first_count, period_seconds);
  second_.measure(readings.second_count, period_seconds);

  const StopReason stop_reason = safety_.update({
      .is_bumper_pressed = readings.is_bumper_pressed,
      .battery_volts = readings.battery_volts,
      .is_first_stalling = first_.is_stalling(),
      .is_second_stalling = second_.is_stalling(),
      .is_stop_commanded = target.is_stop(),
      .period_seconds = period_seconds,
  });

  float setpoint_rps = 0.0f;
  if (stop_reason == StopReason::kNone && target.is_open_loop_power) {
    first_.set_power(target.first);
    second_.set_power(target.second);
  } else if (stop_reason == StopReason::kNone) {
    setpoint_rps = follow(target, period_seconds);
  } else if (safety_.allows_backing_away() && is_backing_away(target)) {
    setpoint_rps = follow(slowed_for_backing_away(target), period_seconds);
  } else {
    first_.stop();
    second_.stop();
  }

  return {
      .setpoint_rps = setpoint_rps,
      .first = first_.state(),
      .second = second_.state(),
      .filtered_battery_volts = safety_.filtered_battery_volts(),
      .stop_reason = stop_reason,
      .should_pi_shut_down = safety_.should_pi_shut_down(),
  };
}

bool Drivetrain::is_backing_away(const Target& target) const {
  const float first_forward = target.first * forward_.first;
  const float second_forward = target.second * forward_.second;
  const bool is_moving = first_forward != 0.0f || second_forward != 0.0f;
  return !target.is_open_loop_power && is_moving && first_forward <= 0.0f &&
         second_forward <= 0.0f;
}

float Drivetrain::follow(const Target& target, float period_seconds) {
  // One share for both wheels, so an arc keeps its curve while ramping.
  const float share =
      std::min(first_.allowed_share(target.first, period_seconds),
               second_.allowed_share(target.second, period_seconds));
  const float setpoint_rps = first_.follow(target.first, share, period_seconds);
  second_.follow(target.second, share, period_seconds);
  return setpoint_rps;
}
