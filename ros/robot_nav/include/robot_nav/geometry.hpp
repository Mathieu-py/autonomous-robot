#pragma once

#include <cmath>

// Positions and poses on the floor, in metres. No ROS.
namespace robot_nav {

struct Point2d {
  double x_m;
  double y_m;
};

struct Pose2d {
  double x_m;
  double y_m;
  double yaw_rad;
};

// A ray's end in base_link, from the LiDAR's pose on the robot and the ray's
// angle in the LiDAR's frame.
inline Point2d point_in_base(const Pose2d& laser, double range_m,
                             double angle_rad) {
  const double base_angle_rad = laser.yaw_rad + angle_rad;
  return {laser.x_m + range_m * std::cos(base_angle_rad),
          laser.y_m + range_m * std::sin(base_angle_rad)};
}

// A point in the frame of a pose: x ahead of it, y to its left.
inline Point2d point_relative_to(const Pose2d& pose, const Point2d& point) {
  const double dx = point.x_m - pose.x_m;
  const double dy = point.y_m - pose.y_m;
  return {dx * std::cos(pose.yaw_rad) + dy * std::sin(pose.yaw_rad),
          -dx * std::sin(pose.yaw_rad) + dy * std::cos(pose.yaw_rad)};
}

// The other way: a point given relative to a pose, in the pose's frame.
inline Point2d point_from(const Pose2d& pose, const Point2d& relative) {
  return {pose.x_m + relative.x_m * std::cos(pose.yaw_rad) -
              relative.y_m * std::sin(pose.yaw_rad),
          pose.y_m + relative.x_m * std::sin(pose.yaw_rad) +
              relative.y_m * std::cos(pose.yaw_rad)};
}

}  // namespace robot_nav
