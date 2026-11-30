// Plans a path on /map with our A* from the robot's map pose to each
// /goal_pose (RViz's 2D Goal Pose, tools/goal_runs.py), keeping the robot's
// radius clear of walls, and publishes it on /plan: empty when there's none.

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/map_meta_data.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/a_star.hpp"
#include "robot_nav/cost_grid.hpp"
#include "robot_nav/scan_stop.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace robot_nav {

class PlannerNode : public rclcpp::Node {
 public:
  PlannerNode()
      : Node("planner"),
        robot_radius_m_(declare_parameter("robot_radius_m", kRobotRadiusM)),
        inflation_radius_m_(
            declare_parameter("inflation_radius_m", kInflationRadiusM)),
        base_frame_(declare_parameter("base_frame", "base_link")),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_) {
    path_publisher_ = create_publisher<nav_msgs::msg::Path>("plan", 1);
    // Latched, as SLAM Toolbox and map_server publish it.
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).transient_local(),
        [this](const nav_msgs::msg::OccupancyGrid& msg) { on_map(msg); });
    goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10,
        [this](const geometry_msgs::msg::PoseStamped& msg) { on_goal(msg); });
  }

 private:
  // As nav2.yaml's costmaps: the deck, and the clearance kept from walls.
  static constexpr double kRobotRadiusM = 0.12;
  static constexpr double kInflationRadiusM = 0.35;

  void on_map(const nav_msgs::msg::OccupancyGrid& map) {
    map_frame_ = map.header.frame_id;
    map_info_ = map.info;
    grid_.emplace(map.data, map.info.width, map.info.height,
                  map.info.resolution, robot_radius_m_, inflation_radius_m_);
  }

  void on_goal(const geometry_msgs::msg::PoseStamped& goal) {
    const auto start = std::chrono::steady_clock::now();
    const std::vector<Cell> cells = plan_to(goal);
    const std::chrono::duration<double, std::milli> planning_time =
        std::chrono::steady_clock::now() - start;
    publish(cells, goal);
    if (!cells.empty()) {
      RCLCPP_INFO(get_logger(), "Planned %.2f m in %.0f ms",
                  path_length_m(cells), planning_time.count());
    }
  }

  // Empty, with the reason logged, when there's no path.
  std::vector<Cell> plan_to(const geometry_msgs::msg::PoseStamped& goal) {
    if (!grid_) {
      RCLCPP_WARN(get_logger(), "No map yet");
      return {};
    }
    if (goal.header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "Goal in %s, not the map's frame %s",
                  goal.header.frame_id.c_str(), map_frame_.c_str());
      return {};
    }
    const std::optional<Cell> start = robot_cell();
    if (!start) {
      return {};
    }
    const Cell goal_cell = cell_at(goal.pose.position.x, goal.pose.position.y);
    if (!grid_->contains(*start) || !grid_->contains(goal_cell)) {
      RCLCPP_WARN(get_logger(), "The robot or the goal is off the map");
      return {};
    }
    if (!is_clear_to_drive_up_to(goal_cell)) {
      RCLCPP_WARN(get_logger(),
                  "The goal is within %.2f m of a wall or unmapped space: "
                  "too near to drive up to",
                  goal_clearance_m());
      return {};
    }
    std::vector<Cell> cells = AStar(*grid_).plan(*start, goal_cell);
    if (cells.empty()) {
      RCLCPP_WARN(get_logger(), "No path from the robot to the goal");
    }
    return cells;
  }

  // Nearer a wall, the follower's LiDAR stop could hold the robot short of it.
  bool is_clear_to_drive_up_to(Cell goal) const {
    return grid_->wall_distance_m(goal) >= goal_clearance_m();
  }

  // The cell covers where in their cells the wall and the goal lie. Must stay
  // within the inflation radius, past which wall_distance_m is infinite.
  double goal_clearance_m() const {
    return robot_radius_m_ + kStopMarginM + map_info_.resolution;
  }

  // Logs when there's no map -> base_link transform yet.
  std::optional<Cell> robot_cell() {
    try {
      const auto robot = tf_buffer_.lookupTransform(map_frame_, base_frame_,
                                                    tf2::TimePointZero);
      return cell_at(robot.transform.translation.x,
                     robot.transform.translation.y);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN(get_logger(), "No robot pose on the map: %s", e.what());
      return std::nullopt;
    }
  }

  // The map's origin isn't rotated, as SLAM Toolbox and map_server give it.
  Cell cell_at(double x_m, double y_m) const {
    return {static_cast<int>(std::floor((x_m - map_info_.origin.position.x) /
                                        map_info_.resolution)),
            static_cast<int>(std::floor((y_m - map_info_.origin.position.y) /
                                        map_info_.resolution))};
  }

  geometry_msgs::msg::Point centre_of(Cell cell) const {
    geometry_msgs::msg::Point centre;
    centre.x =
        map_info_.origin.position.x + (cell.col + 0.5) * map_info_.resolution;
    centre.y =
        map_info_.origin.position.y + (cell.row + 0.5) * map_info_.resolution;
    return centre;
  }

  double path_length_m(const std::vector<Cell>& cells) const {
    double length_m = 0.0;
    for (size_t i = 1; i < cells.size(); ++i) {
      length_m += std::hypot(cells[i].col - cells[i - 1].col,
                             cells[i].row - cells[i - 1].row) *
                  map_info_.resolution;
    }
    return length_m;
  }

  // Cell centres, each facing the next; the last is the goal itself.
  void publish(const std::vector<Cell>& cells,
               const geometry_msgs::msg::PoseStamped& goal) {
    nav_msgs::msg::Path path;
    path.header.frame_id = goal.header.frame_id;
    path.header.stamp = now();
    for (size_t i = 0; i + 1 < cells.size(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = centre_of(cells[i]);
      const double yaw = std::atan2(cells[i + 1].row - cells[i].row,
                                    cells[i + 1].col - cells[i].col);
      pose.pose.orientation.z = std::sin(yaw / 2.0);
      pose.pose.orientation.w = std::cos(yaw / 2.0);
      path.poses.push_back(pose);
    }
    if (!cells.empty()) {
      geometry_msgs::msg::PoseStamped end = goal;
      end.header = path.header;
      path.poses.push_back(end);
    }
    path_publisher_->publish(path);
  }

  double robot_radius_m_;
  double inflation_radius_m_;
  std::string base_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string map_frame_;
  nav_msgs::msg::MapMetaData map_info_;
  std::optional<CostGrid> grid_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
      map_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      goal_subscription_;
};

}  // namespace robot_nav

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_nav::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
