#pragma once

#include "devices/motor.h"
#include "drive/drivetrain.h"
#include "drive/wheel.h"
#include "pico/types.h"

// The robot's wiring and motor tuning.

inline constexpr uint kFirstEncoderPinA = 2;
inline constexpr uint kSecondEncoderPinA = 6;
inline constexpr uint kFirstMotorPinA = 10;
inline constexpr uint kSecondMotorPinA = 12;
inline constexpr uint kFirstBumperPin = 14;
inline constexpr uint kSecondBumperPin = 15;
inline constexpr uint kBatteryPin = 28;
inline constexpr uint kImuSdaPin = 4;  // I2C0
inline constexpr uint kImuSclPin = 5;
inline constexpr uint kBatteryAdcInput =
    kBatteryPin - 26;  // GP26-29 are ADC 0-3

// 33k/10k divider; 12-bit ADC on a 3.3 V reference.
inline constexpr float kBatteryVoltsPerCount =
    3.3f / 4095.0f * (33.0f + 10.0f) / 10.0f;

// From robot.yaml, through CMakeLists.txt.
inline constexpr float kTicksPerRev = ROBOT_TICKS_PER_REV;
inline constexpr float kMaxWheelRps = ROBOT_MAX_WHEEL_RPS;
inline constexpr float kMaxWheelAccelRps2 = ROBOT_MAX_WHEEL_ACCEL_RPS2;
inline constexpr ForwardSigns kForwardSigns = {
    .first = ROBOT_FIRST_MOTOR_REVERSED ? -1.0f : 1.0f,
    .second = ROBOT_SECOND_MOTOR_REVERSED ? -1.0f : 1.0f};

constexpr Wheel::Config wheel_config(const MotorGains& gains) {
  return {.ticks_per_rev = kTicksPerRev,
          .max_accel_rps2 = kMaxWheelAccelRps2,
          .max_power = Motor::kMaxPower,
          .gains = gains};
}

// Gains from results/sysid/2026-11-09-run01 (see results/README.md).
inline constexpr Wheel::Config kFirstWheelConfig = wheel_config({.k_s = 0.012f,
                                                                 .k_v = 0.345f,
                                                                 .k_a = 0.0174f,
                                                                 .k_p = 0.277f,
                                                                 .k_i = 5.48f});
inline constexpr Wheel::Config kSecondWheelConfig =
    wheel_config({.k_s = 0.010f,
                  .k_v = 0.349f,
                  .k_a = 0.0171f,
                  .k_p = 0.272f,
                  .k_i = 5.54f});
