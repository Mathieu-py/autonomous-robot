// Plans a path on /map with our A* from the robot's map pose to each
// /goal_pose (RViz's 2D Goal Pose, tools/goal_runs.py), keeping the robot's
// radius clear of walls, and publishes it on /plan: empty when there's none.
// On each new map it plans again, and sends the new path if the old one is
// now shut or costs clearly more. With explore set, it explores: it chooses
// the goals itself, frontier by frontier (explorer.hpp), shown on /frontiers,
// until it's back at the start; a goal from RViz ends that, as does a goal
// dropped while the Pico reports a low battery. Where the bumper hit
// (bumper_hits, from the follower) stays a wall, as the LiDAR can't see it.

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_nav/a_star.hpp"
#include "robot_nav/cost_grid.hpp"
#include "robot_nav/explorer.hpp"
#include "robot_nav/frontiers.hpp"
#include "robot_nav/local_planner.hpp"
#include "robot_nav/scan_in_base.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace robot_nav {

class PlannerNode : public rclcpp::Node {
 public:
  PlannerNode()
      : Node("planner"),
        robot_radius_m_(declare_parameter<double>("robot_radius_m")),
        inflation_radius_m_(declare_parameter<double>("inflation_radius_m")),
        base_frame_(declare_parameter("base_frame", "base_link")),
        should_explore_(declare_parameter("explore", false)),
        explorer_(declare_parameter("explore_max_distance_m", 8.0),
                  declare_parameter("explore_time_s", 900.0)),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_) {
    // Latched, so a follower that starts late still gets the current path.
    path_publisher_ = create_publisher<nav_msgs::msg::Path>(
        "plan", rclcpp::QoS(1).transient_local());
    frontier_publisher_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("frontiers", 1);
    // Latched, as SLAM Toolbox and map_server publish it.
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).transient_local(),
        [this](const nav_msgs::msg::OccupancyGrid& msg) { on_map(msg); });
    goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10,
        [this](const geometry_msgs::msg::PoseStamped& msg) { on_goal(msg); });
    reached_subscription_ =
        create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_reached", 10,
            [this](const geometry_msgs::msg::PoseStamped& msg) {
              on_result(msg, true);
            });
    dropped_subscription_ =
        create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_dropped", 10,
            [this](const geometry_msgs::msg::PoseStamped& msg) {
              on_result(msg, false);
            });
    hit_subscription_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
        "bumper_hits", 10,
        [this](const geometry_msgs::msg::PolygonStamped& msg) {
          on_bumper_hit(msg);
        });
    // Latched, as pico_bridge publishes it.
    pico_stop_subscription_ = create_subscription<std_msgs::msg::String>(
        "pico/stop_reason", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String& msg) {
          pico_stop_reason_ = msg.data;
        });
  }

 private:
  // Nearer the goal than this, a new map can't change the way much.
  static constexpr double kReplanFromM = 0.3;
  // A new path is sent only if it costs this much less, so near-equal ways
  // don't swap back and forth as the map changes.
  static constexpr double kReplanSavingM = 0.5;
  // Past this from the robot, a path cell that's no longer passable shuts it:
  // nearer, the robot may be within its radius of a wall, as A* allows.
  static constexpr double kShutBeyondM = 0.2;
  // A result for a goal this near the current one, facing the same way, is its.
  static constexpr double kSameGoalM = 0.02;
  static constexpr double kSameGoalRad = 0.02;
  // As pico_bridge publishes it, from the firmware's name.
  static constexpr char kLowBattery[] = "low battery";

  void on_map(const nav_msgs::msg::OccupancyGrid& map) {
    map_frame_ = map.header.frame_id;
    placement_ = {map.info.origin.position.x, map.info.origin.position.y,
                  map.info.resolution};
    occupancy_ = with_specks_filled(map.data, map.info.width, map.info.height);
    build_grid(map.info.width, map.info.height);
    const std::optional<Pose2d> robot = robot_pose();
    if (!robot) {
      return;
    }
    if ((should_explore_ || is_exploring()) && !is_on_map(*robot)) {
      RCLCPP_WARN(get_logger(),
                  "The robot is off the map: exploring once a map reaches it");
      return;
    }
    if (should_explore_) {
      should_explore_ = false;
      RCLCPP_INFO(get_logger(), "Exploring");
      explorer_.start(*robot, now().seconds());
    }
    if (is_exploring()) {
      const std::vector<double> costs = costs_from(*robot);
      const std::vector<Frontier> frontiers = frontiers_with(costs);
      publish_markers(frontiers);
      const Explorer::State before = explorer_.state();
      const std::optional<Pose2d> next = explorer_.on_map(
          frontiers, *robot, is_goal_reachable(costs), now().seconds());
      log_if_moved_on(before);
      if (next) {
        drive_to(*next);
        return;
      }
    }
    if (goal_) {
      replan(*robot);
    }
  }

  void on_goal(const geometry_msgs::msg::PoseStamped& goal) {
    should_explore_ = false;
    if (is_exploring()) {
      explorer_.stop();
      RCLCPP_INFO(get_logger(), "Stopped exploring: driving to the goal sent");
    }
    if (goal.header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "Goal in %s, not the map's frame %s",
                  goal.header.frame_id.c_str(), map_frame_.c_str());
      goal_.reset();
      path_.clear();
      publish_path(path_);
      return;
    }
    drive_to({goal.pose.position.x, goal.pose.position.y,
              yaw_rad_from(goal.pose.orientation)});
  }

  // The follower reached or dropped a goal: the current one, unless an
  // earlier goal's report crossed the current one's path.
  void on_result(const geometry_msgs::msg::PoseStamped& result,
                 bool has_arrived) {
    if (!goal_ || !is_current_goal(result)) {
      return;
    }
    goal_.reset();
    path_.clear();
    if (!is_exploring()) {
      return;
    }
    // Otherwise every goal after it is dropped too, and each counted as tried.
    if (!has_arrived && pico_stop_reason_ == kLowBattery) {
      explorer_.stop();
      publish_markers({});
      RCLCPP_WARN(get_logger(),
                  "Battery low: stopped exploring; charge it and start again");
      return;
    }
    tell_explorer(has_arrived);
  }

  // A wall from now on: the next map plans round it, or the explorer moves on.
  void on_bumper_hit(const geometry_msgs::msg::PolygonStamped& hit) {
    if (hit.header.frame_id != map_frame_ || hit.polygon.points.empty() ||
        !grid_) {
      return;
    }
    for (const auto& point : hit.polygon.points) {
      bumped_.push_back({point.x, point.y});
    }
    build_grid(grid_->width(), grid_->height());
    const auto& middle = hit.polygon.points[hit.polygon.points.size() / 2];
    RCLCPP_INFO(get_logger(),
                "Bumper hit at (%.2f, %.2f): a wall there from now on",
                middle.x, middle.y);
  }

  // The grid on occupancy_, with the bumper's walls.
  void build_grid(int width, int height) {
    occupancy_ = with_walls_at(occupancy_, width, height, placement_, bumped_);
    grid_.emplace(occupancy_, width, height, placement_.resolution_m,
                  clearance_m(), inflation_radius_m_);
    grid_if_floor_.emplace(with_unmapped_as_floor(occupancy_), width, height,
                           placement_.resolution_m, clearance_m(),
                           inflation_radius_m_);
  }

  bool is_on_map(const Pose2d& robot) const {
    return grid_->contains(placement_.cell_at({robot.x_m, robot.y_m}));
  }

  // Each cell's cost from the robot, which must be on the map, as A* would pay.
  std::vector<double> costs_from(const Pose2d& robot) const {
    return AStar(*grid_).costs_from(placement_.cell_at({robot.x_m, robot.y_m}));
  }

  // The map's frontiers, with goals the explorer hasn't tried.
  std::vector<Frontier> frontiers_with(const std::vector<double>& costs) const {
    return find_frontiers(occupancy_, *grid_, *grid_if_floor_, costs,
                          placement_, explorer_.tried(), Explorer::kTriedM);
  }

  bool is_exploring() const {
    const Explorer::State state = explorer_.state();
    return state != Explorer::State::kIdle && state != Explorer::State::kDone;
  }

  bool is_current_goal(const geometry_msgs::msg::PoseStamped& result) const {
    return std::hypot(result.pose.position.x - goal_->x_m,
                      result.pose.position.y - goal_->y_m) < kSameGoalM &&
           std::abs(std::remainder(
               yaw_rad_from(result.pose.orientation) - goal_->yaw_rad,
               2.0 * std::numbers::pi)) < kSameGoalRad;
  }

  // Whether the robot can still get to its goal on this map.
  bool is_goal_reachable(const std::vector<double>& costs) const {
    if (!goal_) {
      return true;
    }
    const Cell cell = placement_.cell_at({goal_->x_m, goal_->y_m});
    return grid_->contains(cell) && grid_->is_passable(cell) &&
           std::isfinite(costs[grid_->index(cell)]);
  }

  // Going back, the bumper's walls go, as a foot that's moved on since may
  // have made one.
  void tell_explorer_no_way() {
    if (explorer_.state() == Explorer::State::kReturning && !bumped_.empty()) {
      RCLCPP_WARN(get_logger(),
                  "No way back: trying without the walls where the bumper hit");
      bumped_.clear();
    }
    tell_explorer(false);
  }

  // The goal reached or given up: the explorer's next comes on the next map.
  void tell_explorer(bool has_arrived) {
    const Explorer::State before = explorer_.state();
    explorer_.on_result(has_arrived, now().seconds());
    log_if_moved_on(before);
  }

  void log_if_moved_on(Explorer::State before) {
    const Explorer::State state = explorer_.state();
    if (state == before) {
      return;
    }
    switch (state) {
      case Explorer::State::kReturning:
        RCLCPP_INFO(get_logger(), "%s: going back to the start",
                    explorer_.is_out_of_time(now().seconds())
                        ? "Out of time"
                        : "No frontier left");
        break;
      case Explorer::State::kDone:
        if (explorer_.has_returned()) {
          RCLCPP_INFO(get_logger(), "Explored, and back at the start");
        } else {
          RCLCPP_WARN(get_logger(),
                      "Explored, but couldn't get back to the start");
        }
        publish_markers({});
        break;
      default:
        break;
    }
  }

  // Plans there and sends the path, telling the explorer when there's none.
  void drive_to(const Pose2d& goal) {
    goal_ = goal;
    const auto start = std::chrono::steady_clock::now();
    path_ = plan_to(goal);
    const std::chrono::duration<double, std::milli> planning_time =
        std::chrono::steady_clock::now() - start;
    if (explorer_.state() == Explorer::State::kExploring && path_.size() >= 2) {
      goal_->yaw_rad =
          arriving_yaw_rad(path_);  // the LiDAR sees all round: no turn there
    }
    publish_path(path_);
    if (!path_.empty()) {
      RCLCPP_INFO(get_logger(), "Planned %.2f m to (%.2f, %.2f) in %.0f ms",
                  length_m(path_), goal.x_m, goal.y_m, planning_time.count());
      return;
    }
    goal_.reset();
    if (is_exploring()) {
      tell_explorer_no_way();
    }
  }

  // Sends a new path if the old one is now shut, or the new one costs
  // clearly less; stops the robot if neither gets there.
  void replan(const Pose2d& robot) {
    if (std::hypot(goal_->x_m - robot.x_m, goal_->y_m - robot.y_m) <
            kReplanFromM ||
        path_.size() < 2) {
      return;
    }
    const double old_cost = cost_along(robot, rest_of_path(robot));
    std::vector<Point2d> path = plan_to(*goal_, false);
    const double new_cost = path.empty()
                                ? std::numeric_limits<double>::infinity()
                                : cost_along(robot, path);
    if (!path.empty() && new_cost < old_cost - kReplanSavingM) {
      if (std::isinf(old_cost)) {
        RCLCPP_INFO(get_logger(), "Replanned: the way was shut");
      } else {
        RCLCPP_INFO(get_logger(), "Replanned: a way %.2f cheaper",
                    old_cost - new_cost);
      }
      path_ = std::move(path);
      publish_path(path_);
    } else if (path.empty() && std::isinf(old_cost)) {
      RCLCPP_WARN(get_logger(), "No way to the goal any more: stopping");
      goal_.reset();
      path_.clear();
      publish_path(path_);
      if (is_exploring()) {
        tell_explorer_no_way();
      }
    }
  }

  // The path from its point nearest the robot on.
  std::vector<Point2d> rest_of_path(const Pose2d& robot) const {
    size_t nearest = 0;
    for (size_t i = 1; i < path_.size(); ++i) {
      if (distance_m(robot, path_[i]) < distance_m(robot, path_[nearest])) {
        nearest = i;
      }
    }
    return {path_.begin() + nearest, path_.end()};
  }

  // What A* would pay from the robot along path on this map: infinite if
  // a cell on it, past kShutBeyondM, is no longer passable.
  double cost_along(const Pose2d& robot,
                    const std::vector<Point2d>& path) const {
    double cost = 0.0;
    Point2d from{robot.x_m, robot.y_m};
    for (const Point2d& point : path) {
      const Cell cell = placement_.cell_at(point);
      if (!grid_->contains(cell)) {
        return std::numeric_limits<double>::infinity();
      }
      if (!grid_->is_passable(cell) &&
          distance_m(robot, point) > kShutBeyondM) {
        return std::numeric_limits<double>::infinity();
      }
      cost += std::hypot(point.x_m - from.x_m, point.y_m - from.y_m) *
              grid_->cost_per_m(cell);
      from = point;
    }
    return cost;
  }

  // Cell centres, then the goal itself: the follower reads only its heading.
  // Empty, with the reason logged if should_log, when there's none.
  std::vector<Point2d> plan_to(const Pose2d& goal, bool should_log = true) {
    if (!grid_) {
      RCLCPP_WARN(get_logger(), "No map yet");
      return {};
    }
    const std::optional<Pose2d> robot = robot_pose();
    if (!robot) {
      return {};
    }
    const Cell start = placement_.cell_at({robot->x_m, robot->y_m});
    const Cell goal_cell = placement_.cell_at({goal.x_m, goal.y_m});
    if (!grid_->contains(start) || !grid_->contains(goal_cell)) {
      if (should_log) {
        RCLCPP_WARN(get_logger(), "The robot or the goal is off the map");
      }
      return {};
    }
    if (!grid_->is_passable(goal_cell)) {
      if (should_log) {
        RCLCPP_WARN(get_logger(),
                    "The goal is within %.2f m of a wall or unmapped space: "
                    "too near to drive up to",
                    clearance_m());
      }
      return {};
    }
    // Not the start: teleop or drift can leave the robot nearer a wall.
    const std::vector<Cell> cells = AStar(*grid_).plan(start, goal_cell);
    if (cells.empty()) {
      if (should_log) {
        RCLCPP_WARN(get_logger(), "No path from the robot to the goal");
      }
      return {};
    }
    std::vector<Point2d> path;
    for (size_t i = 0; i + 1 < cells.size(); ++i) {
      path.push_back(placement_.centre_of(cells[i]));
    }
    path.push_back({goal.x_m, goal.y_m});
    return path;
  }

  // What paths and goals keep clear of wall and unmapped cells' centres: the
  // robot's radius and the follower's margin. Not half a cell more for where
  // in its cell a wall lies: that shuts gaps the robot drives through, and the
  // follower sees the wall itself in the LiDAR. Must stay within the inflation
  // radius, past which wall_distance_m is infinite.
  double clearance_m() const {
    return robot_radius_m_ + LocalPlanner::kMarginM;
  }

  // Logs when there's no map -> base_link transform.
  std::optional<Pose2d> robot_pose() {
    try {
      const auto robot = tf_buffer_.lookupTransform(map_frame_, base_frame_,
                                                    tf2::TimePointZero);
      return Pose2d{robot.transform.translation.x,
                    robot.transform.translation.y,
                    yaw_rad_from(robot.transform.rotation)};
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN(get_logger(), "No robot pose on the map: %s", e.what());
      return std::nullopt;
    }
  }

  static double distance_m(const Pose2d& a, const Point2d& b) {
    return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
  }

  // Along the path's last 30 cm.
  static double arriving_yaw_rad(const std::vector<Point2d>& path) {
    const Point2d& end = path.back();
    size_t from = path.size() - 1;
    while (from > 0 && std::hypot(end.x_m - path[from].x_m,
                                  end.y_m - path[from].y_m) < 0.3) {
      --from;
    }
    return std::atan2(end.y_m - path[from].y_m, end.x_m - path[from].x_m);
  }

  static double length_m(const std::vector<Point2d>& path) {
    double length = 0.0;
    for (size_t i = 1; i < path.size(); ++i) {
      length += std::hypot(path[i].x_m - path[i - 1].x_m,
                           path[i].y_m - path[i - 1].y_m);
    }
    return length;
  }

  // The points, the last facing the goal's heading; empty stops the robot.
  void publish_path(const std::vector<Point2d>& points) {
    nav_msgs::msg::Path path;
    path.header.frame_id = map_frame_;
    path.header.stamp = now();
    for (const Point2d& point : points) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = point.x_m;
      pose.pose.position.y = point.y_m;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
    if (!path.poses.empty()) {
      path.poses.back().pose.orientation.z = std::sin(goal_->yaw_rad / 2.0);
      path.poses.back().pose.orientation.w = std::cos(goal_->yaw_rad / 2.0);
    }
    path_publisher_->publish(path);
  }

  // Each frontier's cells, blue if the robot can get near it, else grey, and
  // its goal; and the current goal, as an arrow.
  void publish_markers(const std::vector<Frontier>& frontiers) {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    auto marker = [&](int id, int type, double size, float r, float g,
                      float b) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = map_frame_;
      m.header.stamp = now();
      m.ns = "frontiers";
      m.id = id;
      m.type = type;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = m.scale.z = size;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 1.0;
      return m;
    };
    auto reachable = marker(0, visualization_msgs::msg::Marker::CUBE_LIST,
                            placement_.resolution_m, 0.1f, 0.4f, 1.0f);
    auto unreachable = marker(1, visualization_msgs::msg::Marker::CUBE_LIST,
                              placement_.resolution_m, 0.5f, 0.5f, 0.5f);
    auto goals = marker(2, visualization_msgs::msg::Marker::SPHERE_LIST, 0.08,
                        0.1f, 0.4f, 1.0f);
    for (const Frontier& frontier : frontiers) {
      auto& cells = frontier.goal ? reachable : unreachable;
      for (const Point2d& point : frontier.points) {
        cells.points.push_back(point_msg(point));
      }
      if (frontier.goal) {
        goals.points.push_back(point_msg(*frontier.goal));
      }
    }
    for (auto* m : {&reachable, &unreachable, &goals}) {
      if (!m->points.empty()) {
        markers.markers.push_back(*m);
      }
    }
    if (goal_ && is_exploring()) {
      auto arrow = marker(3, visualization_msgs::msg::Marker::ARROW, 0.0, 1.0f,
                          0.5f, 0.0f);
      arrow.scale.x = 0.3;
      arrow.scale.y = arrow.scale.z = 0.06;
      arrow.pose.position = point_msg({goal_->x_m, goal_->y_m});
      arrow.pose.orientation.z = std::sin(goal_->yaw_rad / 2.0);
      arrow.pose.orientation.w = std::cos(goal_->yaw_rad / 2.0);
      markers.markers.push_back(arrow);
    }
    frontier_publisher_->publish(markers);
  }

  static geometry_msgs::msg::Point point_msg(const Point2d& point) {
    geometry_msgs::msg::Point p;
    p.x = point.x_m;
    p.y = point.y_m;
    return p;
  }

  double robot_radius_m_;
  double inflation_radius_m_;
  std::string base_frame_;
  bool should_explore_;  // until it starts, or a goal comes
  Explorer explorer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string map_frame_;
  GridPlacement placement_{0.0, 0.0, 0.05};
  std::vector<int8_t>
      occupancy_;  // the map's, specks filled, the bumper's walls in
  std::vector<Point2d>
      bumped_;  // in the map frame, kept unless they shut the way back
  std::optional<CostGrid> grid_;
  std::optional<CostGrid>
      grid_if_floor_;           // with unmapped space as floor, for frontiers
  std::optional<Pose2d> goal_;  // until reached, dropped or replaced
  std::vector<Point2d> path_;   // as last sent, to goal_
  std::string pico_stop_reason_ = "none";  // none without pico_bridge
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      frontier_publisher_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
      map_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      goal_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      reached_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      dropped_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr
      hit_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
      pico_stop_subscription_;
};

}  // namespace robot_nav

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_nav::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
