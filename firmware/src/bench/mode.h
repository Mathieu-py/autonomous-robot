#pragma once

#include <cstdint>

// What the firmware runs: kDrive takes commands from the Pi; the others test
// the robot on the bench.
enum class Mode { kDrive, kSpeedTest, kSafetyTest, kSysIdTest };

// Every bench mode starts this long after a serial viewer connects, and stops
// for good on any serial input.
constexpr uint32_t kTestStartDelayMs = 3000;

void announce_test_start(Mode mode);
