#pragma once

#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/geometry.hpp"
#include "robot_nav/ros_conversions.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"

// The latest /scan's echoes in base_link.
namespace robot_nav {

class ScanInBase {
 public:
  ScanInBase(rclcpp::Node& node, tf2_ros::Buffer& tf_buffer,
             std::string base_frame)
      : node_(node),
        tf_buffer_(tf_buffer),
        base_frame_(std::move(base_frame)) {}

  void update(const sensor_msgs::msg::LaserScan& scan) {
    const std::optional<Pose2d> laser = laser_pose(scan.header.frame_id);
    if (!laser) {
      return;
    }
    points_.clear();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float range_m = scan.ranges[i];
      if (!(range_m >= scan.range_min && range_m <= scan.range_max)) {
        continue;  // no echo
      }
      points_.push_back(point_in_base(
          *laser, range_m, scan.angle_min + i * scan.angle_increment));
    }
    stamp_ = scan.header.stamp;
    half_sweep_s_ = scan.scan_time / 2.0;
  }

  const std::vector<Point2d>& points() const { return points_; }

  // Mid-sweep, as scan_restamp.py stamps it; none before the first scan.
  const std::optional<builtin_interfaces::msg::Time>& stamp() const {
    return stamp_;
  }

  // Since the sweep began, half a sweep before its stamp; infinite before the
  // first scan.
  double age_s() const {
    if (!stamp_) {
      return std::numeric_limits<double>::infinity();
    }
    return (node_.now() - rclcpp::Time(*stamp_)).seconds() + half_sweep_s_;
  }

 private:
  std::optional<Pose2d> laser_pose(const std::string& laser_frame) {
    if (!laser_pose_) {
      try {
        const auto laser = tf_buffer_.lookupTransform(base_frame_, laser_frame,
                                                      tf2::TimePointZero);
        laser_pose_ = pose_from(laser.transform);
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                             "No LiDAR pose on the robot: %s", e.what());
      }
    }
    return laser_pose_;
  }

  rclcpp::Node& node_;
  tf2_ros::Buffer& tf_buffer_;
  std::string base_frame_;
  std::optional<Pose2d> laser_pose_;
  std::vector<Point2d> points_;
  std::optional<builtin_interfaces::msg::Time> stamp_;
  double half_sweep_s_ = 0.0;
};

}  // namespace robot_nav
