#pragma once

// Conditions that stop the motors.

enum class StopReason {
  kNone,
  kBumper,
  kLowBattery,
  kFirstStall,
  kSecondStall
};

const char* stop_reason_name(StopReason reason);

struct SafetyInputs {
  bool is_bumper_pressed;
  float battery_volts;
  bool is_first_stalling;
  bool is_second_stalling;
  bool is_stop_commanded;  // a deliberate zero; needed to clear a stop
  float period_seconds;
};

// How long a condition has held without a break.
class HoldTimer {
 public:
  void update(bool is_holding, float period_seconds) {
    seconds_ = is_holding ? seconds_ + period_seconds : 0.0f;
  }
  bool has_held_for(float seconds) const { return seconds_ >= seconds; }

 private:
  float seconds_ = 0.0f;
};

class SafetyMonitor {
 public:
  // Latches a stop until its cause is gone and a stop is commanded.
  StopReason update(const SafetyInputs& inputs);

  // A bumper stop with nothing else wrong: the Pi may back the robot off.
  bool allows_backing_away() const;

  bool should_pi_shut_down() const;
  float filtered_battery_volts() const { return filtered_battery_volts_; }

 private:
  void filter_battery(float battery_volts, float period_seconds);
  void update_low_battery();
  bool is_critically_low() const;
  StopReason active_cause(const SafetyInputs& inputs) const;
  StopReason cause_besides_bumper() const;

  StopReason latched_reason_ = StopReason::kNone;
  // Any other cause during the stop, e.g. a stall backing into something.
  bool is_backing_away_blocked_ = false;
  bool has_battery_reading_ = false;
  float filtered_battery_volts_ = 0.0f;
  bool is_battery_low_ = false;
  HoldTimer critically_low_timer_;
  HoldTimer first_stall_timer_;
  HoldTimer second_stall_timer_;
};
