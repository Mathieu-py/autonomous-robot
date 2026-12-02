#pragma once

#include <cstdint>

#include "drive/safety.h"
#include "drive/wheel.h"

// A speed for each PID loop, or a fixed power (motor identification).
struct Target {
  bool is_open_loop_power;
  float first;
  float second;
  bool is_commanded = true;  // false for the zero after commands stop

  // Only a received zero clears a stop, not the command timeout.
  bool is_stop() const {
    return is_commanded && first == 0.0f && second == 0.0f;
  }
};

struct Readings {
  int32_t first_count;
  int32_t second_count;
  bool is_bumper_pressed;
  float battery_volts;
};

// One control period's results, for the motors and the logs.
struct PeriodReport {
  float setpoint_rps;  // the first wheel's, compared to its last reading
  WheelState first;
  WheelState second;
  float filtered_battery_volts;
  StopReason stop_reason;
  bool should_pi_shut_down;
};

// Which way each motor turns to drive the robot forward: 1 or -1.
struct ForwardSigns {
  float first;
  float second;
};

// Both wheels behind the safety stops; main.cpp does the hardware I/O.
class Drivetrain {
 public:
  Drivetrain(const Wheel& first, const Wheel& second,
             const ForwardSigns& forward)
      : first_(first), second_(second), forward_(forward) {}

  // Measure, check the safety stops, then decide each wheel's power.
  PeriodReport run_period(const Target& target, const Readings& readings,
                          float period_seconds);

 private:
  // Both wheels backward, or one still: away from what the bumper touches.
  bool is_backing_away(const Target& target) const;

  // Ramps both wheels; returns the first wheel's setpoint.
  float follow(const Target& target, float period_seconds);

  Wheel first_;
  Wheel second_;
  ForwardSigns forward_;
  SafetyMonitor safety_;
};
