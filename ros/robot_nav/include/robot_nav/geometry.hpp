#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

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

// A Point2d or a Pose2d.
template <typename T>
concept Position = requires(const T& p) {
  p.x_m;
  p.y_m;
};

inline double distance_m(const Position auto& a, const Position auto& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
}

inline bool is_near_any(const Point2d& point,
                        const std::vector<Point2d>& others,
                        double distance_limit_m) {
  return std::ranges::any_of(others, [&](const Point2d& other) {
    return distance_m(point, other) < distance_limit_m;
  });
}

// In (-pi, pi].
inline double wrapped_angle_rad(double angle_rad) {
  return std::remainder(angle_rad, 2.0 * std::numbers::pi);
}

// Goals this near, facing this nearly the same way, are the same one.
inline constexpr double kSameGoalDistanceM = 0.02;
inline constexpr double kSameGoalAngleRad = 0.02;

inline bool is_same_goal(const Pose2d& a, const Pose2d& b) {
  return distance_m(a, b) < kSameGoalDistanceM &&
         std::abs(wrapped_angle_rad(a.yaw_rad - b.yaw_rad)) < kSameGoalAngleRad;
}

// A LiDAR ray's end in base_link; angle_rad is in the LiDAR's frame.
inline Point2d point_in_base(const Pose2d& laser, double range_m,
                             double angle_rad) {
  const double base_angle_rad = laser.yaw_rad + angle_rad;
  return {laser.x_m + range_m * std::cos(base_angle_rad),
          laser.y_m + range_m * std::sin(base_angle_rad)};
}

// x ahead of the pose, y to its left.
inline Point2d point_relative_to(const Pose2d& pose, const Point2d& point) {
  const double dx = point.x_m - pose.x_m;
  const double dy = point.y_m - pose.y_m;
  return {dx * std::cos(pose.yaw_rad) + dy * std::sin(pose.yaw_rad),
          -dx * std::sin(pose.yaw_rad) + dy * std::cos(pose.yaw_rad)};
}

// The inverse of point_relative_to.
inline Point2d point_from(const Pose2d& pose, const Point2d& relative) {
  return {pose.x_m + relative.x_m * std::cos(pose.yaw_rad) -
              relative.y_m * std::sin(pose.yaw_rad),
          pose.y_m + relative.x_m * std::sin(pose.yaw_rad) +
              relative.y_m * std::cos(pose.yaw_rad)};
}

}  // namespace robot_nav
