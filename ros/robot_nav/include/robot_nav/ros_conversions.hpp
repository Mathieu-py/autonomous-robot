#pragma once

#include <cmath>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "robot_nav/geometry.hpp"

// Between geometry.hpp's types and ROS messages, turning about the vertical
// only.
namespace robot_nav {

inline double yaw_rad_from(const geometry_msgs::msg::Quaternion& q) {
  return 2.0 * std::atan2(q.z, q.w);
}

inline geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw_rad) {
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw_rad / 2.0);
  q.w = std::cos(yaw_rad / 2.0);
  return q;
}

inline Pose2d pose_from(const geometry_msgs::msg::Pose& pose) {
  return {pose.position.x, pose.position.y, yaw_rad_from(pose.orientation)};
}

inline Pose2d pose_from(const geometry_msgs::msg::Transform& transform) {
  return {transform.translation.x, transform.translation.y,
          yaw_rad_from(transform.rotation)};
}

inline geometry_msgs::msg::Point point_msg(const Point2d& point) {
  geometry_msgs::msg::Point msg;
  msg.x = point.x_m;
  msg.y = point.y_m;
  return msg;
}

inline geometry_msgs::msg::Pose pose_msg(const Pose2d& pose) {
  geometry_msgs::msg::Pose msg;
  msg.position = point_msg({pose.x_m, pose.y_m});
  msg.orientation = quaternion_from_yaw(pose.yaw_rad);
  return msg;
}

}  // namespace robot_nav
