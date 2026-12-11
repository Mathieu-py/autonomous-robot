#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "bench/phase_sequence.h"
#include "drive/drivetrain.h"
#include "periodic_timer.h"
#include "pico/time.h"

// kDrive takes commands from the Pi; the others are bench tests.
enum class Mode { kDrive, kSpeedTest, kSafetyTest, kSysIdTest };

// What a bench test drives and logs; print_row's columns match csv_header.
struct TestSpec {
  const char* name = "";
  std::span<const Phase> phases = {};
  bool is_open_loop_power = false;
  const char* csv_header = "";
  void (*print_row)(int64_t t_ms, size_t phase,
                    const PeriodReport& report) = nullptr;
};

// Counts down once a serial viewer connects, then drives the wheels through the
// mode's phases and logs CSV.
class MotorTest {
 public:
  MotorTest(Mode mode, absolute_time_t now);

  void start_countdown(absolute_time_t now);

  // Stops the test for good.
  void stop_on_input();

  Target target(absolute_time_t now) const;

  // A CSV row while running, sensor readings while idle.
  void log(absolute_time_t now, const PeriodReport& report);

 private:
  int64_t elapsed_ms(absolute_time_t now) const;  // negative until the start
  void print_stop_change(StopReason stop_reason);
  void print_idle_status(const PeriodReport& report) const;

  TestSpec spec_;
  PhaseSequence sequence_;
  absolute_time_t start_time_ = at_the_end_of_time;  // set on connect
  bool is_stopped_by_input_ = false;
  bool was_running_ = false;
  PeriodicTimer idle_status_timer_;
  StopReason last_stop_reason_ = StopReason::kNone;
};
