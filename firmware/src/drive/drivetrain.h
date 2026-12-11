#pragma once

#include <cstdint>

#include "drive/safety.h"
#include "drive/wheel.h"

// Speeds in rev/s, or power fractions if is_open_loop_power.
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

struct PeriodReport {
  float setpoint_rps;  // the first wheel's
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

  PeriodReport run_period(const Target& target, const Readings& readings,
                          float period_seconds);

 private:
  // Both wheels backward, or one backward and one still.
  bool is_backing_away(const Target& target) const;

  // Returns the first wheel's setpoint.
  float follow(const Target& target, float period_seconds);

  Wheel first_;
  Wheel second_;
  ForwardSigns forward_;
  SafetyMonitor safety_;
};
