#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "robot_nav/frontiers.hpp"
#include "robot_nav/geometry.hpp"

// Frontier exploration's choices, for the planner, on each new map. It drives
// to the cheapest frontier's goal, keeping it until the frontier goes, the
// robot is there or the follower drops it, and tries each place once; then,
// once no frontier is left or time runs out, it goes back to where it started.
// In metres throughout: SLAM's grid moves and grows with each map. No ROS.
namespace robot_nav {

class Explorer {
 public:
  enum class State { kIdle, kExploring, kReturning, kDone };

  // A goal this near one already reached or dropped is no use: the LiDAR
  // didn't see past its frontier from there (under a sofa, or round a
  // corner), or the robot couldn't get there. find_frontiers looks past them.
  static constexpr double kTriedM = 0.5;
  // This near its goal it's there: the next map chooses again, without the
  // follower's turn and settling, which only the start needs.
  static constexpr double kThereM = 0.15;
  // A frontier still there with its goal this near the robot can't be seen
  // past from here either.
  static constexpr double kAtRobotM = 0.4;
  // No frontier cell this near its goal, a cell more than a goal can be from
  // one, and its frontier has gone.
  static constexpr double kFrontierGoneM = kSeeFromM + 0.05;
  static constexpr int kEmptyMapsToReturn = 4;  // a second apart
  // Going back, once it can't, it tries again on each map for this long: a
  // person in a doorway moves on.
  static constexpr double kReturnS = 60.0;
  // Failing again later than this, it got on in between: the follower finds
  // its way blocked in 10 s.
  static constexpr double kGotOnS = 20.0;

  Explorer(double max_distance_m, double time_budget_s)
      : max_distance_m_(max_distance_m), time_budget_s_(time_budget_s) {}

  State state() const { return state_; }

  // Back where it started, rather than given up on the way.
  bool has_returned() const { return has_returned_; }

  bool is_out_of_time(double now_s) const {
    return now_s - start_s_ > time_budget_s_;
  }

  // Goals reached or dropped, for find_frontiers to look past.
  const std::vector<Point2d>& tried() const { return tried_; }

  // Starts from the robot's pose.
  void start(const Pose2d& robot, double now_s) {
    start_ = robot;
    start_s_ = now_s;
    state_ = State::kExploring;
  }

  void stop() {
    state_ = State::kIdle;
    goal_.reset();
  }

  // After each new map: a new goal to drive to, if it changes. A goal the
  // map now shuts off is chosen again, not counted as tried.
  std::optional<Pose2d> on_map(const std::vector<Frontier>& frontiers,
                               const Pose2d& robot, bool is_goal_reachable,
                               double now_s) {
    switch (state_) {
      case State::kExploring:
        return explore(frontiers, robot, is_goal_reachable, now_s);
      case State::kReturning:
        return goal_ ? std::nullopt
                     : std::optional(set_goal(start_));  // again, after a drop
      default:
        return std::nullopt;
    }
  }

  // The follower reached or dropped the goal, or there's no way to it. The
  // next map chooses the next one, past the places tried.
  void on_result(bool has_arrived, double now_s) {
    if (state_ == State::kExploring && goal_) {
      tried_.push_back({goal_->x_m, goal_->y_m});
    }
    goal_.reset();
    if (state_ == State::kReturning) {
      if (!last_failed_s_ || now_s - *last_failed_s_ > kGotOnS) {
        stuck_since_s_ = now_s;
      }
      last_failed_s_ = now_s;
      if (has_arrived || now_s - stuck_since_s_ >= kReturnS) {
        has_returned_ = has_arrived;
        state_ = State::kDone;
      }
    }
  }

 private:
  std::optional<Pose2d> explore(const std::vector<Frontier>& frontiers,
                                const Pose2d& robot, bool is_goal_reachable,
                                double now_s) {
    if (is_out_of_time(now_s)) {
      return go_back();
    }
    if (goal_ && is_goal_reachable && !is_tried({goal_->x_m, goal_->y_m}) &&
        has_frontier_near(frontiers, *goal_)) {
      if (distance_m(robot, *goal_) < kThereM) {
        tried_.push_back({goal_->x_m, goal_->y_m});
      }
      return std::nullopt;  // keep it
    }
    goal_.reset();
    const std::vector<const Frontier*> candidates = untried(frontiers);
    if (candidates.empty()) {
      return ++empty_maps_ >= kEmptyMapsToReturn ? std::optional(go_back())
                                                 : std::nullopt;
    }
    empty_maps_ = 0;
    if (counts_as_tried_here(candidates, robot)) {
      return std::nullopt;  // the next map has goals further along those,
                            // nearer than the rest
    }
    const Point2d next =
        *(*std::ranges::min_element(
              candidates, {},
              [](const Frontier* frontier) { return frontier->cost; }))
             ->goal;
    return set_goal({next.x_m, next.y_m,
                     std::atan2(next.y_m - robot.y_m, next.x_m - robot.x_m)});
  }

  // Those with a goal, near enough the start and not tried.
  std::vector<const Frontier*> untried(
      const std::vector<Frontier>& frontiers) const {
    std::vector<const Frontier*> candidates;
    for (const Frontier& frontier : frontiers) {
      if (frontier.goal &&
          distance_m(start_, *frontier.goal) <= max_distance_m_ &&
          !is_tried(*frontier.goal)) {
        candidates.push_back(&frontier);
      }
    }
    return candidates;
  }

  // Counts goals already at the robot, if any, as tried: the LiDAR can't
  // clear their frontiers from here.
  bool counts_as_tried_here(const std::vector<const Frontier*>& candidates,
                            const Pose2d& robot) {
    bool is_any_here = false;
    for (const Frontier* frontier : candidates) {
      if (distance_m(robot, *frontier->goal) < kAtRobotM) {
        tried_.push_back(*frontier->goal);
        is_any_here = true;
      }
    }
    return is_any_here;
  }

  bool is_tried(const Point2d& goal) const {
    for (const Point2d& tried : tried_) {
      if (std::hypot(tried.x_m - goal.x_m, tried.y_m - goal.y_m) < kTriedM) {
        return true;
      }
    }
    return false;
  }

  // One without a goal isn't worth reaching: it's behind a wall, say.
  static bool has_frontier_near(const std::vector<Frontier>& frontiers,
                                const Pose2d& goal) {
    for (const Frontier& frontier : frontiers) {
      if (!frontier.goal) {
        continue;
      }
      for (const Point2d& point : frontier.points) {
        if (distance_m(goal, point) <= kFrontierGoneM) {
          return true;
        }
      }
    }
    return false;
  }

  Pose2d go_back() {
    state_ = State::kReturning;
    return set_goal(start_);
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
  int empty_maps_ = 0;          // in a row, with no frontier to go to
  double stuck_since_s_ = 0.0;  // going back
  std::optional<double> last_failed_s_;
  bool has_returned_ = false;
};

}  // namespace robot_nav
