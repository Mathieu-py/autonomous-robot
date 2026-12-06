// The last guard before the wheels: relays cmd_vel_nav to /cmd_vel, but sends
// zero instead while the command would bring the robot within 3 cm of
// something /scan shows before it could stop, or while the scan is over 0.5 s
// old. Zero too when the commands stop while it's moving, sooner than the
// bridge's 1 s, and on Ctrl+C, a kill or a closed terminal.

#include <chrono>
#include <csignal>
#include <memory>
#include <string>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/safety_stop.hpp"
#include "robot_nav/scan_in_base.hpp"
#include "robot_nav/velocity_ramp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace robot_nav {
namespace {

volatile std::sig_atomic_t is_exit_requested = 0;

void request_exit(int) { is_exit_requested = 1; }

}  // namespace

class SafetyStopNode : public rclcpp::Node {
 public:
  SafetyStopNode()
      : Node("safety_stop"),
        robot_radius_m_(declare_parameter<double>("robot_radius_m")),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        scan_(*this, tf_buffer_, declare_parameter("base_frame", "base_link")) {
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_nav", 10,
        [this](const geometry_msgs::msg::Twist& msg) { on_command(msg); });
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan& msg) { scan_.update(msg); });
    timer_ = create_wall_timer(std::chrono::duration<double>(kPeriodS),
                               [this] { on_tick(); });
  }

  // A few times over, as pico_bridge listens best effort; else it repeats the
  // last command for 1 s.
  void stop_on_exit() {
    if (!is_moving_ && zeros_left_ == 0) {
      return;  // teleop may be driving
    }
    for (int i = 0; i < kZeros; ++i) {
      publisher_->publish(geometry_msgs::msg::Twist{});
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

 private:
  static constexpr double kPeriodS = 0.05;  // as the follower's
  static constexpr double kMaxScanAgeS = 0.5;
  static constexpr double kInputTimeoutS = 0.2;
  static constexpr int kZeros = 3;

  void on_command(const geometry_msgs::msg::Twist& twist) {
    last_command_ = now();
    const Velocity command{twist.linear.x, twist.angular.z};
    const double scan_age_s = scan_.age_s();
    if (command == Velocity{}) {
      publish(twist);
    } else if (scan_age_s > kMaxScanAgeS) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "No recent scan: stopping");
      publish(geometry_msgs::msg::Twist{});
    } else if (must_stop(scan_.points(), command, robot_radius_m_,
                         scan_age_s + kPeriodS)) {
      // The LiDAR stamps the start of its sweep, so this covers every point.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Something too near to stop for: stopping");
      publish(geometry_msgs::msg::Twist{});
    } else {
      publish(twist);
    }
  }

  void on_tick() {
    if (is_moving_ && (now() - last_command_).seconds() > kInputTimeoutS) {
      RCLCPP_WARN(get_logger(), "Commands stopped: stopping");
      zeros_left_ = kZeros;
    }
    if (zeros_left_ > 0) {
      publish(geometry_msgs::msg::Twist{});
      --zeros_left_;
    }
  }

  void publish(const geometry_msgs::msg::Twist& twist) {
    publisher_->publish(twist);
    is_moving_ = twist.linear.x != 0.0 || twist.angular.z != 0.0;
  }

  double robot_radius_m_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  ScanInBase scan_;
  bool is_moving_ = false;
  int zeros_left_ = 0;
  rclcpp::Time last_command_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
      command_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      scan_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robot_nav

int main(int argc, char** argv) {
  // Our own Ctrl+C, kill and closed-terminal handling, so the node can still
  // stop the robot.
  rclcpp::init(argc, argv, rclcpp::InitOptions(),
               rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, robot_nav::request_exit);
  std::signal(SIGTERM, robot_nav::request_exit);
  std::signal(SIGHUP, robot_nav::request_exit);
  const auto node = std::make_shared<robot_nav::SafetyStopNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (!robot_nav::is_exit_requested) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  node->stop_on_exit();
  rclcpp::shutdown();
  return 0;
}
