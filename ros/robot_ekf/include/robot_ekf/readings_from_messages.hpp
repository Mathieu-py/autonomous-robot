#pragma once

#include <cstddef>

#include "nav_msgs/msg/odometry.hpp"
#include "robot_ekf/ekf.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace robot_ekf {

inline WheelReading wheel_reading(const nav_msgs::msg::Odometry& odom) {
  // In the 6x6 twist covariance, ordered x, y, z, roll, pitch, yaw.
  constexpr size_t kSpeedVarianceIndex = 0, kTurnVarianceIndex = 35;
  const auto& twist = odom.twist;
  return {twist.twist.linear.x, twist.twist.angular.z,
          twist.covariance[kSpeedVarianceIndex],
          twist.covariance[kTurnVarianceIndex]};
}

inline GyroReading gyro_reading(const sensor_msgs::msg::Imu& imu) {
  constexpr size_t kTurnVarianceIndex = 8;  // in the 3x3, ordered x, y, z
  return {imu.angular_velocity.z,
          imu.angular_velocity_covariance[kTurnVarianceIndex]};
}

}  // namespace robot_ekf
