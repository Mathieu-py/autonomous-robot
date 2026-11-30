// Drives /plan's path with our pure pursuit: /cmd_vel from the robot's map
// pose 20 times a second, ramped within the wheels' limits. Waits while /scan
// shows something in the way or the pose or scan is stale. Quiet once
// stopped, so teleop can drive; its last zero also clears a Pico stop.

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav/scan_stop.hpp"
#include "robot_nav/velocity_ramp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace robot_nav {
namespace {

// A turn about the vertical only, as everything on a flat floor.
double yaw_rad_from(const geometry_msgs::msg::Quaternion& q) {
  return 2.0 * std::atan2(q.z, q.w);
}

}  // namespace

class FollowerNode : public rclcpp::Node {
 public:
  FollowerNode()
      : Node("follower"),
        robot_radius_m_(declare_parameter("robot_radius_m", kRobotRadiusM)),
        base_frame_(declare_parameter("base_frame", "base_link")),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_) {
    velocity_publisher_ =
        create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    path_subscription_ = create_subscription<nav_msgs::msg::Path>(
        "plan", 1, [this](const nav_msgs::msg::Path& msg) { on_path(msg); });
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan& msg) { on_scan(msg); });
    timer_ = create_wall_timer(std::chrono::duration<double>(kPeriodS),
                               [this] { on_tick(); });
  }

 private:
  static constexpr double kPeriodS = 0.05;       // as nav2.yaml's controller
  static constexpr double kRobotRadiusM = 0.12;  // as the planner's
  // Older than this, localization, the EKF or the LiDAR has stopped.
  static constexpr double kMaxAgeS = 0.5;

  void on_path(const nav_msgs::msg::Path& path) {
    map_frame_ = path.header.frame_id;
    std::vector<Pose2d> poses;
    for (const auto& stamped : path.poses) {
      poses.push_back({stamped.pose.position.x, stamped.pose.position.y,
                       yaw_rad_from(stamped.pose.orientation)});
    }
    follower_.follow(std::move(poses));
    if (follower_.is_stopped()) {
      RCLCPP_INFO(get_logger(), "Empty path: stopping");
    } else {
      RCLCPP_INFO(get_logger(), "Following a path of %zu poses",
                  path.poses.size());
    }
  }

  // Keeps the scan's points in base_link.
  void on_scan(const sensor_msgs::msg::LaserScan& scan) {
    const std::optional<Pose2d> laser = laser_pose(scan.header.frame_id);
    if (!laser) {
      return;
    }
    scan_points_.clear();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float range_m = scan.ranges[i];
      if (!(range_m >= scan.range_min && range_m <= scan.range_max)) {
        continue;  // no echo
      }
      const double angle_rad =
          laser->yaw_rad + scan.angle_min + i * scan.angle_increment;
      scan_points_.push_back({laser->x_m + range_m * std::cos(angle_rad),
                              laser->y_m + range_m * std::sin(angle_rad)});
    }
    scan_stamp_ = scan.header.stamp;
  }

  void on_tick() {
    const bool was_following = !follower_.is_stopped();
    const bool was_moving = ramp_.current() != Velocity{};
    const Velocity command = ramp_.step_toward(target_velocity(), kPeriodS);
    if (was_following || was_moving) {
      publish(command);
    }
    if (was_following && follower_.is_stopped()) {
      RCLCPP_INFO(get_logger(), "At the goal");
    }
  }

  // Zero while the pose or scan is missing or stale, or something's in the way.
  Velocity target_velocity() {
    if (follower_.is_stopped()) {
      return {};
    }
    const std::optional<Pose2d> robot = robot_pose();
    if (!robot) {
      return {};
    }
    if (age_s(scan_stamp_) > kMaxAgeS) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "No recent scan: waiting");
      return {};
    }
    const Velocity target = follower_.velocity_from(*robot);
    if (target.speed_mps > 0.0 &&
        is_in_the_way(scan_points_, target.speed_mps, robot_radius_m_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Something in the way: waiting");
      return {};
    }
    return target;
  }

  // Logs when there's no recent map -> base_link transform.
  std::optional<Pose2d> robot_pose() {
    geometry_msgs::msg::TransformStamped robot;
    try {
      robot = tf_buffer_.lookupTransform(map_frame_, base_frame_,
                                         tf2::TimePointZero);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "No robot pose on the map: %s", e.what());
      return std::nullopt;
    }
    if (age_s(robot.header.stamp) > kMaxAgeS) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "The robot's map pose is stale: waiting");
      return std::nullopt;
    }
    return Pose2d{robot.transform.translation.x, robot.transform.translation.y,
                  yaw_rad_from(robot.transform.rotation)};
  }

  // The LiDAR's fixed pose on the robot, looked up once.
  std::optional<Pose2d> laser_pose(const std::string& laser_frame) {
    if (!laser_pose_) {
      try {
        const auto laser = tf_buffer_.lookupTransform(base_frame_, laser_frame,
                                                      tf2::TimePointZero);
        laser_pose_ =
            Pose2d{laser.transform.translation.x, laser.transform.translation.y,
                   yaw_rad_from(laser.transform.rotation)};
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "No LiDAR pose on the robot: %s", e.what());
      }
    }
    return laser_pose_;
  }

  double age_s(const builtin_interfaces::msg::Time& stamp) {
    return (now() - rclcpp::Time(stamp)).seconds();
  }

  void publish(const Velocity& command) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = command.speed_mps;
    twist.angular.z = command.turn_radps;
    velocity_publisher_->publish(twist);
  }

  double robot_radius_m_;
  std::string base_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string map_frame_;
  PathFollower follower_;
  VelocityRamp ramp_;
  std::optional<Pose2d> laser_pose_;
  std::vector<Point2d> scan_points_;
  builtin_interfaces::msg::Time scan_stamp_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      scan_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robot_nav

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_nav::FollowerNode>());
  rclcpp::shutdown();
  return 0;
}
