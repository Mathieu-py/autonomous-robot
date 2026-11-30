#pragma once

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

}  // namespace robot_nav
