#pragma once

#include <cstdint>

// kDrive takes commands from the Pi; the others are bench tests.
enum class Mode { kDrive, kSpeedTest, kSafetyTest, kSysIdTest };

// From a serial viewer connecting to the test starting.
inline constexpr uint32_t kTestStartDelayMs = 3000;

void announce_test_start(Mode mode);
