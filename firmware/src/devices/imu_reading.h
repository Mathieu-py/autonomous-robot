#pragma once

#include <array>
#include <cstdint>

// The MPU-6050's range settings, 0-3: each step doubles the range.
inline constexpr uint8_t kAccelRangeSetting = 1;  // ±4 g
inline constexpr uint8_t kGyroRangeSetting = 1;   // ±500 °/s

// The 14 bytes from ACCEL_XOUT_H: accel, temperature, gyro.
using ImuBytes = std::array<uint8_t, 14>;

struct Vector3 {
  float x;
  float y;
  float z;
};

struct ImuReading {
  Vector3 accel_mps2;
  Vector3 gyro_radps;
};

ImuReading imu_reading_from_bytes(const ImuBytes& bytes);
