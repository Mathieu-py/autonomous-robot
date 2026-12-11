#pragma once

#include <cstddef>

#include "nav_msgs/msg/odometry.hpp"
#include "robot_ekf/ekf.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace robot_ekf {

// Indexes in a message's 6x6 covariance, ordered x, y, z, roll, pitch, yaw.
inline constexpr size_t kXX = 0, kXY = 1, kXYaw = 5, kYX = 6, kYY = 7,
                        kYYaw = 11, kZZ = 14, kRollRoll = 21, kPitchPitch = 28,
                        kYawX = 30, kYawY = 31, kYawYaw = 35;

inline WheelReading wheel_reading(const nav_msgs::msg::Odometry& odom) {
  const auto& twist = odom.twist;
  return {twist.twist.linear.x, twist.twist.angular.z, twist.covariance[kXX],
          twist.covariance[kYawYaw]};
}

inline GyroReading gyro_reading(const sensor_msgs::msg::Imu& imu) {
  constexpr size_t kZZIn3x3 = 8;
  return {imu.angular_velocity.z, imu.angular_velocity_covariance[kZZIn3x3]};
}

}  // namespace robot_ekf
