#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "robot_nav/frontiers.hpp"
#include "robot_nav/geometry.hpp"

// Chooses where to drive on each new map: the cheapest untried frontier, then
// back to the start once none is left or time runs out.
namespace robot_nav {

class Explorer {
 public:
  enum class State { kIdle, kExploring, kReturning, kDone };

  // A goal this near one already reached or dropped counts as tried.
  static constexpr double kTriedDistanceM = 0.5;
  // This near its goal, it moves on without waiting for the follower.
  static constexpr double kGoalReachedDistanceM = 0.15;
  // A frontier whose goal is this near the robot can't be seen past from here.
  static constexpr double kAlreadyVisitedDistanceM = 0.4;
  // With no frontier cell this near the goal, the frontier has gone.
  static constexpr double kMaxGoalToFrontierM = kFrontierViewDistanceM + 0.05;
  static constexpr int kEmptyMapsBeforeReturn = 4;  // a second apart
  // How long it keeps trying to go back: a person in the way moves on.
  static constexpr double kReturnRetryTimeS = 60.0;
  // A failure this long after the last means it moved on in between.
  static constexpr double kNewBlockageGapS = 20.0;

  Explorer(double max_distance_m, double time_budget_s)
      : max_distance_m_(max_distance_m), time_budget_s_(time_budget_s) {}

  State state() const { return state_; }

  // False if it gave up on the way.
  bool has_returned() const { return has_returned_; }

  bool is_out_of_time(double now_s) const {
    return now_s - start_s_ > time_budget_s_;
  }

  const std::vector<Point2d>& tried() const { return tried_; }

  void start(const Pose2d& robot, double now_s) {
    start_ = robot;
    start_s_ = now_s;
    state_ = State::kExploring;
  }

  void stop() {
    state_ = State::kIdle;
    goal_.reset();
  }

  // Returns the new goal, if it changes.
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

  // The goal was reached, dropped or can't be reached; the next map chooses
  // again.
  void on_result(bool has_arrived, double now_s) {
    if (state_ == State::kExploring && goal_) {
      tried_.push_back({goal_->x_m, goal_->y_m});
    }
    goal_.reset();
    if (state_ == State::kReturning) {
      if (!last_failed_s_ || now_s - *last_failed_s_ > kNewBlockageGapS) {
        stuck_since_s_ = now_s;
      }
      last_failed_s_ = now_s;
      if (has_arrived || now_s - stuck_since_s_ >= kReturnRetryTimeS) {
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
      if (distance_m(robot, *goal_) < kGoalReachedDistanceM) {
        tried_.push_back({goal_->x_m, goal_->y_m});
      }
      return std::nullopt;  // keep it
    }
    goal_.reset();
    const std::vector<const Frontier*> candidates = untried(frontiers);
    if (candidates.empty()) {
      return ++empty_maps_ >= kEmptyMapsBeforeReturn ? std::optional(go_back())
                                                     : std::nullopt;
    }
    empty_maps_ = 0;
    if (counts_as_tried_here(candidates, robot)) {
      return std::nullopt;  // the next map looks further along them
    }
    const Point2d next =
        *(*std::ranges::min_element(
              candidates, {},
              [](const Frontier* frontier) { return frontier->cost; }))
             ->goal;
    return set_goal({next.x_m, next.y_m,
                     std::atan2(next.y_m - robot.y_m, next.x_m - robot.x_m)});
  }

  // Reachable, near enough the start and not tried.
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

  // Returns whether any goal is already at the robot, counting those as tried.
  bool counts_as_tried_here(const std::vector<const Frontier*>& candidates,
                            const Pose2d& robot) {
    bool is_any_here = false;
    for (const Frontier* frontier : candidates) {
      if (distance_m(robot, *frontier->goal) < kAlreadyVisitedDistanceM) {
        tried_.push_back(*frontier->goal);
        is_any_here = true;
      }
    }
    return is_any_here;
  }

  bool is_tried(const Point2d& goal) const {
    for (const Point2d& tried : tried_) {
      if (std::hypot(tried.x_m - goal.x_m, tried.y_m - goal.y_m) <
          kTriedDistanceM) {
        return true;
      }
    }
    return false;
  }

  // Ignores frontiers the robot can't reach.
  static bool has_frontier_near(const std::vector<Frontier>& frontiers,
                                const Pose2d& goal) {
    for (const Frontier& frontier : frontiers) {
      if (!frontier.goal) {
        continue;
      }
      for (const Point2d& point : frontier.points) {
        if (distance_m(goal, point) <= kMaxGoalToFrontierM) {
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
