// Drives /plan's path to cmd_vel_nav, which safety_stop_node guards on its way
// to /cmd_vel: our pure pursuit from the robot's map pose 20 times a second,
// ramped within the wheels' limits, and round what /scan shows with the local
// planner. At the goal it waits for localization to settle and creeps the
// last centimetres. After a bumper hit it backs up, remembers the spot and
// goes round it; any other Pico stop drops the path, as does no headway along
// it for 10 s. Waits while the pose or scan is stale. Quiet once stopped, so
// teleop can drive; its last zero also clears a Pico stop.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/bumper_recovery.hpp"
#include "robot_nav/goal_settler.hpp"
#include "robot_nav/local_planner.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav/scan_in_base.hpp"
#include "robot_nav/velocity_ramp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace robot_nav {

class FollowerNode : public rclcpp::Node {
 public:
  FollowerNode()
      : Node("follower"),
        robot_radius_m_(declare_parameter<double>("robot_radius_m")),
        base_frame_(declare_parameter("base_frame", "base_link")),
        odom_frame_(declare_parameter("odom_frame", "odom")),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_),
        scan_(*this, tf_buffer_, base_frame_),
        local_planner_(robot_radius_m_, PathFollower::kTurnRadps) {
    velocity_publisher_ =
        create_publisher<geometry_msgs::msg::Twist>("cmd_vel_nav", 10);
    path_subscription_ = create_subscription<nav_msgs::msg::Path>(
        "plan", 1, [this](const nav_msgs::msg::Path& msg) { on_path(msg); });
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan& msg) { scan_.update(msg); });
    // Latched, as pico_bridge publishes it.
    pico_stop_subscription_ = create_subscription<std_msgs::msg::String>(
        "pico/stop_reason", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String& msg) { pico_stop_reason_ = msg.data; });
    timer_ = create_wall_timer(std::chrono::duration<double>(kPeriodS),
                               [this] { on_tick(); });
  }

 private:
  static constexpr double kPeriodS = 0.05;  // as nav2.yaml's controller
  // Older than this, localization, the EKF or the LiDAR has stopped.
  static constexpr double kMaxAgeS = 0.5;
  // As pico_bridge publishes them, from the firmware's names.
  static constexpr char kNoPicoStop[] = "none";
  static constexpr char kBumperStop[] = "bumper";
  // Further than this can't matter within the local planner's horizon.
  static constexpr double kObstacleRangeM = 1.5;
  static constexpr double kAvoidAheadM = 1.0;
  static constexpr double kBlockedS = 10.0;

  void on_path(const nav_msgs::msg::Path& path) {
    map_frame_ = path.header.frame_id;
    std::vector<Pose2d> poses;
    for (const auto& stamped : path.poses) {
      poses.push_back({stamped.pose.position.x, stamped.pose.position.y,
                       yaw_rad_from(stamped.pose.orientation)});
    }
    forget_obstacles();
    settler_.finish();
    follower_.follow(std::move(poses));
    if (follower_.is_stopped()) {
      RCLCPP_INFO(get_logger(), "Empty path: stopping");
    } else {
      RCLCPP_INFO(get_logger(), "Following a path of %zu poses",
                  path.poses.size());
    }
  }

  void on_tick() {
    const bool was_quiet = is_quiet();
    const Velocity command = ramp_.step_toward(target_velocity(), kPeriodS);
    if (!was_quiet) {
      publish(command);
    }
  }

  bool is_pico_stopped() const { return pico_stop_reason_ != kNoPicoStop; }

  // No path or settling, and the last command sent was zero.
  bool is_quiet() const {
    return follower_.is_stopped() && !settler_.is_active() &&
           ramp_.current() == Velocity{};
  }

  Velocity target_velocity() {
    if (follower_.is_stopped() && !settler_.is_active()) {
      return {};
    }
    const std::optional<Pose2d> robot = robot_pose();
    if (is_pico_stopped()) {
      return pico_stopped_velocity(robot);
    }
    if (recovery_.is_active()) {  // the Pico cleared once the bumper was free
      recovery_.finish();
      RCLCPP_INFO(get_logger(), "Backed off the bumper hit: going round it");
    }
    if (!robot) {
      return {};
    }
    if (settler_.is_active()) {
      return settling_velocity(*robot);
    }
    if (scan_.age_s() > kMaxAgeS) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "No recent scan: waiting");
      return {};
    }
    const Velocity preferred = follower_.velocity_from(*robot, ramp_.current().turn_radps);
    if (follower_.is_stopped()) {
      settler_.start(follower_.goal());
      return {};
    }
    if (!follower_.is_driving()) {
      return preferred;  // turning to the goal's heading, on the spot
    }
    return avoiding_velocity(*robot, preferred);
  }

  // Still while localization settles, then creeping straight to the goal.
  Velocity settling_velocity(const Pose2d& robot) {
    const bool was_creeping = settler_.is_creeping();
    const Velocity command = settler_.velocity(robot, kPeriodS);
    const Point2d goal = settler_.goal_from(robot);
    if (!was_creeping && settler_.is_creeping()) {
      RCLCPP_INFO(get_logger(), "Settled with the goal %+.1f cm ahead: creeping to it",
                  100.0 * goal.x_m);
    }
    if (!settler_.is_active()) {
      RCLCPP_INFO(get_logger(), "At the goal, now %+.1f cm ahead and %+.1f cm left",
                  100.0 * goal.x_m, 100.0 * goal.y_m);
    }
    return command;
  }

  // A bumper hit backs up, then sends zero, which clears the Pico's stop once
  // the bumper is free. Any other stop, or a bumper still pressed after that,
  // drops the path; its zero clears the stop once its cause has gone.
  Velocity pico_stopped_velocity(const std::optional<Pose2d>& robot) {
    if (pico_stop_reason_ == kBumperStop && robot && !recovery_.has_given_up()) {
      if (!recovery_.is_active()) {
        recovery_.start(*robot);
        ramp_ = VelocityRamp();  // the Pico has the wheels still, not mid-turn
        const std::vector<Point2d> hit = recovery_.hit_points();
        remembered_.insert(remembered_.end(), hit.begin(), hit.end());
        RCLCPP_WARN(get_logger(), "Bumper hit: backing up to go round it");
      }
      const Velocity backing = recovery_.velocity(*robot, kPeriodS);
      if (!recovery_.has_given_up()) {
        return backing;
      }
    }
    RCLCPP_WARN(get_logger(),
                "The Pico stopped the motors (%s): dropping the path",
                pico_stop_reason_.c_str());
    drop_path();
    return {};
  }

  // Pure pursuit's command unless something's in its way; then round it,
  // toward the first path point past it.
  Velocity avoiding_velocity(const Pose2d& robot, const Velocity& preferred) {
    const std::vector<Point2d> obstacles = obstacles_around(robot);
    const double keep_clear_m = robot_radius_m_ + LocalPlanner::kMarginM;
    const auto is_blocked = [&](const Pose2d& point) {
      const Point2d p = point_relative_to(robot, {point.x_m, point.y_m});
      return std::any_of(obstacles.begin(), obstacles.end(), [&](const Point2d& o) {
        return std::hypot(o.x_m - p.x_m, o.y_m - p.y_m) < keep_clear_m;
      });
    };
    const Pose2d& target =
        follower_.target_beyond(robot, PathFollower::kLookaheadM, kAvoidAheadM, is_blocked);
    // Going round from as soon as the path ahead, or the way to it, is
    // blocked, not at the last moment.
    const bool is_path_ahead_clear =
        !follower_.is_blocked_within(robot, kAvoidAheadM, is_blocked) &&
        !PathFollower::is_blocked_toward(robot, target, is_blocked);
    // About as far as pure pursuit's horizon reaches at cruising speed.
    std::vector<Point2d> path_ahead;
    for (const Pose2d& p : follower_.points_within(robot, PathFollower::kLookaheadM)) {
      path_ahead.push_back(point_relative_to(robot, {p.x_m, p.y_m}));
    }
    const Velocity command = local_planner_.choose(
        ramp_.current(), is_path_ahead_clear ? std::optional(preferred) : std::nullopt,
        path_ahead, point_relative_to(robot, {target.x_m, target.y_m}), obstacles,
        follower_.approach_speed_mps(robot));
    if (command != preferred) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Something in the way: going round it");
    }
    // Standing still, or sliding along something that shuts the path.
    if (follower_.closest_index() > furthest_index_) {
      furthest_index_ = follower_.closest_index();
      blocked_s_ = 0.0;
    } else {
      blocked_s_ += kPeriodS;
    }
    if (blocked_s_ > kBlockedS) {
      RCLCPP_WARN(get_logger(),
                  "Blocked: no further along the path for %.0f s, dropping it", kBlockedS);
      drop_path();
      return {};
    }
    return command;
  }

  // The scan's echoes and the remembered bumper hits, in base_link.
  std::vector<Point2d> obstacles_around(const Pose2d& robot) {
    std::vector<Point2d> obstacles;
    const std::optional<Pose2d> moved = moved_since_scan();
    for (const Point2d& p : scan_.points()) {
      const Point2d now = moved ? point_relative_to(*moved, p) : p;
      if (std::hypot(now.x_m, now.y_m) <= kObstacleRangeM) {
        obstacles.push_back(now);
      }
    }
    for (const Point2d& p : remembered_) {
      obstacles.push_back(point_relative_to(robot, p));
    }
    return obstacles;
  }

  // Where the robot is now, in base_link as it was when the scan began: by
  // odometry, smooth where the map pose jumps. At 0.2 m/s a scan up to 0.15 s
  // old is otherwise up to 3 cm out.
  std::optional<Pose2d> moved_since_scan() {
    if (!scan_.stamp()) {
      return std::nullopt;
    }
    try {
      const auto now = tf_buffer_.lookupTransform(odom_frame_, base_frame_,
                                                  tf2::TimePointZero);
      // Stamped mid-sweep, a scan can be newer than the odometry.
      const rclcpp::Time scan_time(*scan_.stamp());
      const auto then = scan_time > rclcpp::Time(now.header.stamp)
                            ? now
                            : tf_buffer_.lookupTransform(odom_frame_, base_frame_, scan_time);
      const Pose2d then_pose{then.transform.translation.x, then.transform.translation.y,
                             yaw_rad_from(then.transform.rotation)};
      const Point2d now_in_then = point_relative_to(
          then_pose, {now.transform.translation.x, now.transform.translation.y});
      return Pose2d{now_in_then.x_m, now_in_then.y_m,
                    yaw_rad_from(now.transform.rotation) - then_pose.yaw_rad};
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Scan points left where they were seen: %s", e.what());
      return std::nullopt;
    }
  }

  void drop_path() {
    follower_.follow({});
    forget_obstacles();
    settler_.finish();
  }

  void forget_obstacles() {
    remembered_.clear();
    recovery_.finish();
    furthest_index_ = 0;
    blocked_s_ = 0.0;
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
    if ((now() - rclcpp::Time(robot.header.stamp)).seconds() > kMaxAgeS) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "The robot's map pose is stale: waiting");
      return std::nullopt;
    }
    return Pose2d{robot.transform.translation.x, robot.transform.translation.y,
                  yaw_rad_from(robot.transform.rotation)};
  }

  void publish(const Velocity& command) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = command.speed_mps;
    twist.angular.z = command.turn_radps;
    velocity_publisher_->publish(twist);
  }

  double robot_radius_m_;
  std::string base_frame_;
  std::string odom_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  ScanInBase scan_;
  LocalPlanner local_planner_;
  std::string map_frame_;
  PathFollower follower_;
  VelocityRamp ramp_;
  BumperRecovery recovery_;
  GoalSettler settler_;
  std::vector<Point2d> remembered_;  // bumper hits, in the map frame
  size_t furthest_index_ = 0;  // along the path
  double blocked_s_ = 0.0;     // since it last got further
  std::string pico_stop_reason_ = kNoPicoStop;  // none without pico_bridge
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
      scan_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
      pico_stop_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robot_nav

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_nav::FollowerNode>());
  rclcpp::shutdown();
  return 0;
}
