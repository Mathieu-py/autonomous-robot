#include "drive/drivetrain.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "stop_reason_printer.h"

namespace {

constexpr float kPeriodSeconds = 0.02f;
constexpr Wheel::Config kWheelConfig = {
    .ticks_per_rev = 100.0f,
    .max_accel_rps2 = 5.0f,
    .max_power = 0.95f,
    .gains =
        {.k_s = 0.01f, .k_v = 0.35f, .k_a = 0.017f, .k_p = 0.27f, .k_i = 5.5f},
};
constexpr Target kForwardTarget = {
    .is_open_loop_power = false, .first = 1.0f, .second = 1.0f};
constexpr Target kStopTarget = {
    .is_open_loop_power = false, .first = 0.0f, .second = 0.0f};
constexpr Target kTimedOutTarget = {.is_open_loop_power = false,
                                    .first = 0.0f,
                                    .second = 0.0f,
                                    .is_commanded = false};
constexpr ForwardSigns kNeitherReversed = {.first = 1.0f, .second = 1.0f};

Drivetrain make_drivetrain() {
  return Drivetrain(Wheel(kWheelConfig, 0), Wheel(kWheelConfig, 0),
                    kNeitherReversed);
}

Readings readings(int32_t first_count, int32_t second_count,
                  bool is_bumper_pressed = false) {
  return {.first_count = first_count,
          .second_count = second_count,
          .is_bumper_pressed = is_bumper_pressed,
          .battery_volts = 12.0f};
}

TEST(Drivetrain, MeasuresSpeedFromCounts) {
  Drivetrain drivetrain = make_drivetrain();
  // 2 ticks of 100 per rev in 0.02 s is 1 rev/s.
  const PeriodReport report =
      drivetrain.run_period(kForwardTarget, readings(2, -2), kPeriodSeconds);
  EXPECT_NEAR(report.first.speed_rps, 1.0f, 1e-4);
  EXPECT_NEAR(report.second.speed_rps, -1.0f, 1e-4);
}

TEST(Drivetrain, MeasuresSpeedAcrossACountWrap) {
  constexpr int32_t kNearMax = std::numeric_limits<int32_t>::max() - 1;
  Drivetrain drivetrain(Wheel(kWheelConfig, kNearMax), Wheel(kWheelConfig, 0),
                        kNeitherReversed);
  // max - 1 to min + 1 is 3 ticks forward.
  const PeriodReport report = drivetrain.run_period(
      kForwardTarget, readings(std::numeric_limits<int32_t>::min() + 1, 0),
      kPeriodSeconds);
  EXPECT_NEAR(report.first.speed_rps, 1.5f, 1e-4);
}

TEST(Drivetrain, RampsTowardASpeedTarget) {
  Drivetrain drivetrain = make_drivetrain();
  drivetrain.run_period(kForwardTarget, readings(0, 0), kPeriodSeconds);
  const PeriodReport report =
      drivetrain.run_period(kForwardTarget, readings(0, 0), kPeriodSeconds);
  // 5 rev/s² ramp: 0 then 0.1 rev/s, so 0.05 over the period just measured.
  EXPECT_EQ(report.stop_reason, StopReason::kNone);
  EXPECT_NEAR(report.setpoint_rps, 0.05f, 1e-6);
  EXPECT_GT(report.first.power, 0.0f);
  EXPECT_GT(report.second.power, 0.0f);
}

TEST(Drivetrain, ArcKeepsItsCurveWhileRamping) {
  Drivetrain drivetrain = make_drivetrain();
  const Target arc = {
      .is_open_loop_power = false, .first = 0.5f, .second = 1.5f};
  drivetrain.run_period(arc, readings(0, 0), kPeriodSeconds);
  const PeriodReport report =
      drivetrain.run_period(arc, readings(0, 0), kPeriodSeconds);
  // The second wheel's 0.1 rev/s step is a 15th of its way, so the first wheel
  // also goes a 15th.
  EXPECT_NEAR(report.setpoint_rps, 0.5f / 15.0f / 2.0f, 1e-6);
}

TEST(Drivetrain, PassesOpenLoopPowerThrough) {
  Drivetrain drivetrain = make_drivetrain();
  const Target power = {
      .is_open_loop_power = true, .first = 0.3f, .second = -0.2f};
  const PeriodReport report =
      drivetrain.run_period(power, readings(0, 0), kPeriodSeconds);
  EXPECT_NEAR(report.first.power, 0.3f, 1e-6);
  EXPECT_NEAR(report.second.power, -0.2f, 1e-6);
  EXPECT_NEAR(report.setpoint_rps, 0.0f, 1e-6);
}

TEST(Drivetrain, BumperStopsBothWheels) {
  Drivetrain drivetrain = make_drivetrain();
  drivetrain.run_period(kForwardTarget, readings(0, 0), kPeriodSeconds);
  const PeriodReport report = drivetrain.run_period(
      kForwardTarget, readings(0, 0, true), kPeriodSeconds);
  EXPECT_EQ(report.stop_reason, StopReason::kBumper);
  EXPECT_NEAR(report.first.power, 0.0f, 1e-6);
  EXPECT_NEAR(report.second.power, 0.0f, 1e-6);
}

TEST(Drivetrain, WheelsStayStillWhenAStopClears) {
  Drivetrain drivetrain = make_drivetrain();
  int32_t count = 0;
  for (int i = 0; i < 25; ++i) {
    count += 2;
    drivetrain.run_period(kForwardTarget, readings(count, count),
                          kPeriodSeconds);
  }
  drivetrain.run_period(kForwardTarget, readings(count, count, true),
                        kPeriodSeconds);

  // The ramp restarts from zero, not from the 1 rev/s before the stop.
  const PeriodReport report = drivetrain.run_period(
      kStopTarget, readings(count, count), kPeriodSeconds);
  EXPECT_EQ(report.stop_reason, StopReason::kNone);
  EXPECT_NEAR(report.first.power, 0.0f, 1e-6);
  EXPECT_NEAR(report.second.power, 0.0f, 1e-6);
}

TEST(Drivetrain, TimedOutCommandDoesNotClearAStop) {
  Drivetrain drivetrain = make_drivetrain();
  drivetrain.run_period(kForwardTarget, readings(0, 0, true), kPeriodSeconds);
  EXPECT_EQ(
      drivetrain.run_period(kTimedOutTarget, readings(0, 0), kPeriodSeconds)
          .stop_reason,
      StopReason::kBumper);
  EXPECT_EQ(drivetrain.run_period(kStopTarget, readings(0, 0), kPeriodSeconds)
                .stop_reason,
            StopReason::kNone);
}

TEST(Drivetrain, CreepingWheelUnderFullPowerStops) {
  Drivetrain drivetrain = make_drivetrain();
  const Target first_only = {
      .is_open_loop_power = false, .first = 1.0f, .second = 0.0f};
  PeriodReport report{};
  int32_t count = 0;
  for (int i = 0; i < 75; ++i) {
    count += 1;  // 0.5 rev/s, held back by hand
    report =
        drivetrain.run_period(first_only, readings(count, 0), kPeriodSeconds);
  }
  EXPECT_EQ(report.stop_reason, StopReason::kFirstStall);
  EXPECT_NEAR(report.first.power, 0.0f, 1e-6);
}

TEST(Drivetrain, HeldWheelStopsWhileReversing) {
  Drivetrain drivetrain = make_drivetrain();
  const Target second_backward = {
      .is_open_loop_power = false, .first = 0.0f, .second = -1.0f};
  PeriodReport report{};
  for (int i = 0; i < 50; ++i) {
    report =
        drivetrain.run_period(second_backward, readings(0, 0), kPeriodSeconds);
  }
  EXPECT_EQ(report.stop_reason, StopReason::kSecondStall);
  EXPECT_NEAR(report.second.power, 0.0f, 1e-6);
}

// A floor-loaded wheel at the low-battery cutoff, as a first-order model.
class LoadedWheel {
 public:
  int32_t run_period(float power) {
    constexpr int kStepsPerPeriod = 20;
    constexpr double kStepSeconds = kPeriodSeconds / kStepsPerPeriod;
    for (int i = 0; i < kStepsPerPeriod; ++i) {
      const double drive =
          power * kBatteryShare - kWheelConfig.gains.k_v * speed_;
      const bool is_held_by_friction =
          speed_ == 0.0 && std::fabs(drive) <= kFriction;
      if (is_held_by_friction) {
        continue;
      }
      const double friction =
          std::copysign(kFriction, speed_ != 0.0 ? speed_ : drive);
      double next = speed_ + (drive - friction) /
                                 (kWheelConfig.gains.k_a * kInertia) *
                                 kStepSeconds;
      if (next * speed_ < 0.0) {
        next = 0.0;  // friction stops the wheel, it doesn't reverse it
      }
      revs_ += (speed_ + next) / 2.0 * kStepSeconds;
      speed_ = next;
    }
    return static_cast<int32_t>(std::floor(revs_ * kTicksPerRev));
  }

  static constexpr float kTicksPerRev = 2473.0f;

 private:
  static constexpr double kBatteryShare = 10.5 / 12.0;
  static constexpr double kInertia = 1.5;
  static constexpr double kFriction = 0.03;
  double speed_ = 0.0;
  double revs_ = 0.0;
};

TEST(Drivetrain, LoadedWheelsAtLowBatteryNeverStall) {
  Wheel::Config config = kWheelConfig;
  config.ticks_per_rev = LoadedWheel::kTicksPerRev;
  Drivetrain drivetrain(Wheel(config, 0), Wheel(config, 0), kNeitherReversed);
  LoadedWheel first;
  LoadedWheel second;
  int32_t first_count = 0;
  int32_t second_count = 0;
  float worst_spare_power = 0.0f;
  struct Leg {
    float target_rps;
    int periods;
  };
  for (const Leg leg : {Leg{2.5f, 75}, Leg{-2.5f, 100}, Leg{0.0f, 50}}) {
    const Target target = {.is_open_loop_power = false,
                           .first = leg.target_rps,
                           .second = leg.target_rps};
    for (int i = 0; i < leg.periods; ++i) {
      const PeriodReport report = drivetrain.run_period(
          target, readings(first_count, second_count), kPeriodSeconds);
      ASSERT_EQ(report.stop_reason, StopReason::kNone);
      const float spare_power = std::fabs(
          report.first.power - kWheelConfig.gains.k_v * report.first.speed_rps);
      worst_spare_power = std::max(worst_spare_power, spare_power);
      first_count = first.run_period(report.first.power);
      second_count = second.run_period(report.second.power);
    }
  }
  EXPECT_LT(worst_spare_power, 0.45f);
}

TEST(Drivetrain, TimedOutCommandRampsTheWheelsDown) {
  Wheel::Config config = kWheelConfig;
  config.ticks_per_rev = LoadedWheel::kTicksPerRev;
  Drivetrain drivetrain(Wheel(config, 0), Wheel(config, 0), kNeitherReversed);
  LoadedWheel first;
  LoadedWheel second;
  PeriodReport report{};
  const auto run_period = [&](const Target& target) {
    const Readings counts = readings(first.run_period(report.first.power),
                                     second.run_period(report.second.power));
    report = drivetrain.run_period(target, counts, kPeriodSeconds);
  };
  for (int i = 0; i < 50; ++i) {
    run_period(kForwardTarget);
  }
  run_period(kTimedOutTarget);
  run_period(kTimedOutTarget);
  // Setpoints 1.0 then 0.9, so 0.95 over the period just measured.
  EXPECT_EQ(report.stop_reason, StopReason::kNone);
  EXPECT_NEAR(report.setpoint_rps, 0.95f, 1e-5);
  EXPECT_GT(report.first.power, 0.0f);
}

// As on the robot: the second motor turns backwards to drive forward.
constexpr ForwardSigns kSecondReversed = {.first = 1.0f, .second = -1.0f};

Drivetrain make_robot_drivetrain() {
  return Drivetrain(Wheel(kWheelConfig, 0), Wheel(kWheelConfig, 0),
                    kSecondReversed);
}

// Keep periods under the 0.5 s stall check.
PeriodReport run_pressed(Drivetrain& drivetrain, const Target& target,
                         int periods) {
  PeriodReport report{};
  for (int i = 0; i < periods; ++i) {
    report =
        drivetrain.run_period(target, readings(0, 0, true), kPeriodSeconds);
  }
  return report;
}

TEST(Drivetrain, BacksAwayWhileTheBumperIsPressed) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target backward = {
      .is_open_loop_power = false, .first = -0.4f, .second = 0.4f};
  const PeriodReport report = run_pressed(drivetrain, backward, 10);
  EXPECT_EQ(report.stop_reason, StopReason::kBumper);
  EXPECT_LT(report.first.power, 0.0f);
  EXPECT_GT(report.second.power, 0.0f);
}

TEST(Drivetrain, BacksAwayAlongACurve) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target first_backward = {
      .is_open_loop_power = false, .first = -0.4f, .second = 0.0f};
  const PeriodReport report = run_pressed(drivetrain, first_backward, 10);
  EXPECT_LT(report.first.power, 0.0f);
}

TEST(Drivetrain, BacksAwaySlowly) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target fast_backward = {
      .is_open_loop_power = false, .first = -2.0f, .second = 2.0f};
  const PeriodReport report = run_pressed(drivetrain, fast_backward, 15);
  EXPECT_NEAR(report.setpoint_rps, -0.5f, 1e-6);
}

TEST(Drivetrain, WontDriveForwardWhileTheBumperIsPressed) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target forward = {
      .is_open_loop_power = false, .first = 0.4f, .second = -0.4f};
  const PeriodReport report = run_pressed(drivetrain, forward, 10);
  EXPECT_NEAR(report.first.power, 0.0f, 1e-6);
  EXPECT_NEAR(report.second.power, 0.0f, 1e-6);
}

TEST(Drivetrain, WontTurnOnTheSpotWhileTheBumperIsPressed) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target turn = {
      .is_open_loop_power = false, .first = -0.4f, .second = -0.4f};
  const PeriodReport report = run_pressed(drivetrain, turn, 10);
  EXPECT_NEAR(report.first.power, 0.0f, 1e-6);
  EXPECT_NEAR(report.second.power, 0.0f, 1e-6);
}

TEST(Drivetrain, WontBackAwayOnALowBattery) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target backward = {
      .is_open_loop_power = false, .first = -0.4f, .second = 0.4f};
  Readings pressed_on_low_battery = readings(0, 0, true);
  pressed_on_low_battery.battery_volts = 9.0f;
  PeriodReport report{};
  for (int i = 0; i < 10; ++i) {
    report =
        drivetrain.run_period(backward, pressed_on_low_battery, kPeriodSeconds);
  }
  EXPECT_NEAR(report.first.power, 0.0f, 1e-6);
  EXPECT_NEAR(report.second.power, 0.0f, 1e-6);
}

TEST(Drivetrain, BackingIntoSomethingStopsAndStaysStopped) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target backward = {
      .is_open_loop_power = false, .first = -0.4f, .second = 0.4f};
  float last_power = 1.0f;
  for (int i = 0; i < 150; ++i) {  // wheels held: the counts never move
    const PeriodReport report =
        drivetrain.run_period(backward, readings(0, 0, true), kPeriodSeconds);
    if (i >= 100) {
      last_power = std::max(std::fabs(report.first.power),
                            std::fabs(report.second.power));
      ASSERT_NEAR(last_power, 0.0f, 1e-6) << "period " << i;
    }
  }
}

TEST(Drivetrain, ForwardNeedsAStopOnceTheBumperIsReleased) {
  Drivetrain drivetrain = make_robot_drivetrain();
  const Target backward = {
      .is_open_loop_power = false, .first = -0.4f, .second = 0.4f};
  const Target forward = {
      .is_open_loop_power = false, .first = 0.4f, .second = -0.4f};
  run_pressed(drivetrain, backward, 10);
  // Released, still backing away: allowed until the Pi commands a stop.
  EXPECT_LT(drivetrain.run_period(backward, readings(0, 0), kPeriodSeconds)
                .first.power,
            0.0f);
  EXPECT_NEAR(drivetrain.run_period(forward, readings(0, 0), kPeriodSeconds)
                  .first.power,
              0.0f, 1e-6);
  EXPECT_EQ(drivetrain.run_period(kStopTarget, readings(0, 0), kPeriodSeconds)
                .stop_reason,
            StopReason::kNone);
}

}  // namespace
