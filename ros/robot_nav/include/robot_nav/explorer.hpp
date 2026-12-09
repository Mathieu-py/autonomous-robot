#pragma once

#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

#include "robot_nav/frontiers.hpp"
#include "robot_nav/geometry.hpp"

// Frontier exploration's choices, for the planner. First it turns on the
// spot, so SLAM sees all round; then it drives to the cheapest frontier's
// goal, keeping it until the frontier goes or the follower reaches or drops
// it, and tries each place once; then, once no frontier is left or time runs
// out, it goes back to where it started. In metres throughout: SLAM's grid
// moves and grows with each map. No ROS.
namespace robot_nav {

class Explorer {
 public:
  enum class State { kIdle, kSpinning, kExploring, kReturning, kDone };

  static constexpr int kSpins = 3;  // a third of a turn each
  // A goal this near one already reached or dropped is no use: the LiDAR
  // didn't see past its frontier from there (under a sofa, or round a
  // corner), or the robot couldn't get there. find_frontiers looks past them.
  static constexpr double kTriedM = 0.5;
  // A frontier still there with its goal this near the robot can't be seen
  // past from here either.
  static constexpr double kAtRobotM = 0.4;
  // No frontier cell this near its goal, a cell more than a goal can be from
  // one, and its frontier has gone.
  static constexpr double kFrontierGoneM = kSeeFromM + 0.05;
  static constexpr int kEmptyMapsToReturn = 2;
  // Going back, it tries again on each map until this long has passed: a
  // person in a doorway moves on.
  static constexpr double kReturnS = 60.0;

  Explorer(double max_distance_m, double time_budget_s)
      : max_distance_m_(max_distance_m), time_budget_s_(time_budget_s) {}

  State state() const { return state_; }

  // Back where it started, rather than given up on the way.
  bool has_returned() const { return has_returned_; }

  bool is_out_of_time(double now_s) const { return now_s - start_s_ > time_budget_s_; }

  // Goals reached or dropped, for find_frontiers to look past.
  const std::vector<Point2d>& tried() const { return tried_; }

  // Starts from the robot's pose; returns the first goal, a third of a turn on.
  Pose2d start(const Pose2d& robot, double now_s) {
    start_ = robot;
    start_s_ = now_s;
    spins_ = 0;
    tried_.clear();
    empty_maps_ = 0;
    has_returned_ = false;
    state_ = State::kSpinning;
    return set_goal(spin_goal(1));
  }

  void stop() {
    state_ = State::kIdle;
    goal_.reset();
  }

  // After each new map: a new goal to drive to, if it changes. A goal the
  // map now shuts off is chosen again, not counted as tried.
  std::optional<Pose2d> on_map(const std::vector<Frontier>& frontiers, const Pose2d& robot,
                               bool is_goal_reachable, double now_s) {
    switch (state_) {
      case State::kExploring:
        return explore(frontiers, robot, is_goal_reachable, now_s, true);
      case State::kReturning:
        return goal_ ? std::nullopt : std::optional(set_goal(start_));  // again, after a drop
      default:
        return std::nullopt;
    }
  }

  // After the follower reaches or drops the current goal: the next one, if any.
  std::optional<Pose2d> on_result(bool has_arrived, const std::vector<Frontier>& frontiers,
                                  const Pose2d& robot, double now_s) {
    switch (state_) {
      case State::kSpinning:
        if (has_arrived && ++spins_ < kSpins) {
          return set_goal(spin_goal(spins_ + 1));
        }
        state_ = State::kExploring;
        goal_.reset();
        return explore(frontiers, robot, true, now_s, false);
      case State::kExploring:
        if (goal_) {
          tried_.push_back({goal_->x_m, goal_->y_m});
          goal_.reset();
        }
        return explore(frontiers, robot, true, now_s, false);
      case State::kReturning:
        goal_.reset();
        if (has_arrived || now_s - returning_since_s_ >= kReturnS) {
          has_returned_ = has_arrived;
          state_ = State::kDone;
        }
        return std::nullopt;
      default:
        return std::nullopt;
    }
  }

 private:
  std::optional<Pose2d> explore(const std::vector<Frontier>& frontiers, const Pose2d& robot,
                                bool is_goal_reachable, double now_s, bool is_new_map) {
    if (is_out_of_time(now_s)) {
      return go_back(now_s);
    }
    if (goal_) {
      if (is_goal_reachable && has_frontier_near(frontiers, *goal_)) {
        return std::nullopt;  // keep it
      }
      goal_.reset();
    }
    const std::optional<Point2d> next = cheapest_untried(frontiers, robot);
    if (next) {
      empty_maps_ = 0;
      const double heading_rad = std::atan2(next->y_m - robot.y_m, next->x_m - robot.x_m);
      return set_goal({next->x_m, next->y_m, heading_rad});
    }
    if (is_new_map && ++empty_maps_ >= kEmptyMapsToReturn) {
      return go_back(now_s);
    }
    return std::nullopt;
  }

  // Goals already at the robot count as tried: the LiDAR can't clear their
  // frontiers from where it is.
  std::optional<Point2d> cheapest_untried(const std::vector<Frontier>& frontiers,
                                          const Pose2d& robot) {
    const Frontier* cheapest = nullptr;
    for (const Frontier& frontier : frontiers) {
      if (!frontier.goal || distance_m(start_, *frontier.goal) > max_distance_m_ ||
          is_tried(*frontier.goal)) {
        continue;
      }
      if (distance_m(robot, *frontier.goal) < kAtRobotM) {
        tried_.push_back(*frontier.goal);
        continue;
      }
      if (!cheapest || frontier.cost < cheapest->cost) {
        cheapest = &frontier;
      }
    }
    return cheapest ? cheapest->goal : std::nullopt;
  }

  bool is_tried(const Point2d& goal) const {
    for (const Point2d& tried : tried_) {
      if (std::hypot(tried.x_m - goal.x_m, tried.y_m - goal.y_m) < kTriedM) {
        return true;
      }
    }
    return false;
  }

  static bool has_frontier_near(const std::vector<Frontier>& frontiers, const Pose2d& goal) {
    for (const Frontier& frontier : frontiers) {
      for (const Point2d& point : frontier.points) {
        if (distance_m(goal, point) <= kFrontierGoneM) {
          return true;
        }
      }
    }
    return false;
  }

  Pose2d go_back(double now_s) {
    state_ = State::kReturning;
    returning_since_s_ = now_s;
    return set_goal(start_);
  }

  Pose2d spin_goal(int thirds) const {
    return {start_.x_m, start_.y_m, start_.yaw_rad + thirds * 2.0 * std::numbers::pi / 3.0};
  }

  Pose2d set_goal(const Pose2d& goal) {
    goal_ = goal;
    return goal;
  }

  static double distance_m(const Pose2d& a, const Point2d& b) {
    return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
  }

  static double distance_m(const Pose2d& a, const Pose2d& b) {
    return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
  }

  double max_distance_m_;
  double time_budget_s_;
  State state_ = State::kIdle;
  Pose2d start_{0.0, 0.0, 0.0};
  double start_s_ = 0.0;
  std::optional<Pose2d> goal_;
  std::vector<Point2d> tried_;  // goals reached or dropped
  int spins_ = 0;
  int empty_maps_ = 0;  // in a row, with no frontier to go to
  double returning_since_s_ = 0.0;
  bool has_returned_ = false;
};

}  // namespace robot_nav
