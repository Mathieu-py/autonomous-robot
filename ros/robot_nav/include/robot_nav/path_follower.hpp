#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/velocity_ramp.hpp"

// Pure pursuit along a path to its last pose: turns on the spot to face the
// path, follows it, then turns to the goal's heading.
namespace robot_nav {

class PathFollower {
 public:
  // Cruising speed falls from kCruiseSpeedMps at kOpenClearanceM to
  // kTightSpeedMps at kTightClearanceM.
  static constexpr double kCruiseSpeedMps = 0.4;
  static constexpr double kOpenClearanceM = 0.15;
  static constexpr double kTightSpeedMps = 0.2;
  static constexpr double kTightClearanceM = 0.1;
  static constexpr double kLookaheadM = 0.4;
  // Turns tighter than this are slower. At it, cruising, the outer wheel
  // reaches its 0.46 m/s limit (robot.yaml).
  static constexpr double kSlowTurnRadiusM = 0.57;
  static constexpr double kMinTurningSpeedMps = 0.1;
  // A little under the ramp's limits, so the ramp keeps up.
  static constexpr double kBrakingShare = 0.8;
  static constexpr double kBrakingMps2 =
      kBrakingShare * VelocityRamp::kMaxAccelMps2;
  static constexpr double kTurnBrakingRadps2 =
      kBrakingShare * VelocityRamp::kMaxTurnAccelRadps2;
  static constexpr double kMinApproachSpeedMps = 0.05;
  // Facing further from the path than this, it turns on the spot.
  static constexpr double kSpotTurnThresholdRad = 0.785;
  // Faster turns smear the scans SLAM matches.
  static constexpr double kSpotTurnRadps = 1.5;
  static constexpr double kMaxDrivingTurnRadps = 1.0;
  // Arrived within kArrivalDistanceM of the goal, or within kGoalToleranceM
  // once the goal is beside or behind it.
  static constexpr double kArrivalDistanceM = 0.01;
  static constexpr double kGoalToleranceM = 0.05;
  static constexpr double kGoalYawToleranceRad = 0.02;
  // How late the map pose shows a command's effect, as measured.
  static constexpr double kDriveLagS = 0.09;
  // How far apart it checks points along a line.
  static constexpr double kLineCheckStepM = 0.02;

  // An empty path stops the robot.
  void follow(std::vector<Pose2d> path) {
    path_ = std::move(path);
    closest_index_ = 0;
    phase_ = path_.empty() ? Phase::kStopped : Phase::kDriving;
  }

  bool is_stopped() const { return phase_ == Phase::kStopped; }

  // Only while there is a path.
  const Pose2d& goal() const { return path_.back(); }

  // Not yet turning to the goal's heading.
  bool is_driving() const { return phase_ == Phase::kDriving; }

  // Along the path from its closest point, which never goes back.
  double remaining_m(const Pose2d& robot) const {
    double length_m = distance_m(robot, path_[closest_index_]);
    for (size_t i = closest_index_ + 1; i < path_.size(); ++i) {
      length_m += distance_m(path_[i - 1], path_[i]);
    }
    return length_m;
  }

  static double speed_for_clearance_mps(double clearance_m) {
    const double openness = std::clamp(
        (clearance_m - kTightClearanceM) / (kOpenClearanceM - kTightClearanceM),
        0.0, 1.0);
    return kTightSpeedMps + openness * (kCruiseSpeedMps - kTightSpeedMps);
  }

  // The local planner's top speed, slowing near the goal.
  double approach_speed_mps(const Pose2d& robot, double cruise_mps) const {
    return regulated_speed_mps(0.0, distance_m(robot, path_.back()),
                               cruise_mps);
  }

  // The path's points from the closest on, up to distance_m_ahead.
  std::span<const Pose2d> points_within(const Pose2d& robot,
                                        double distance_m_ahead) const {
    size_t end = closest_index_;
    while (end < path_.size() &&
           distance_m(robot, path_[end]) <= distance_m_ahead) {
      ++end;
    }
    return std::span(path_).subspan(closest_index_, end - closest_index_);
  }

  template <typename IsBlocked>
  bool is_blocked_within(const Pose2d& robot, double distance_m_ahead,
                         IsBlocked is_blocked) const {
    return std::ranges::any_of(points_within(robot, distance_m_ahead),
                               is_blocked);
  }

  // The first clear point past any blocked one and at least min_distance_m
  // away, else the goal.
  template <typename IsBlocked>
  const Pose2d& target_beyond(const Pose2d& robot, double min_distance_m,
                              double blocked_ahead_m,
                              IsBlocked is_blocked) const {
    const auto near = points_within(robot, blocked_ahead_m);
    const auto blocked = std::ranges::find_if(near, is_blocked);
    const size_t from =
        closest_index_ + (blocked == near.end() ? 0 : blocked - near.begin());
    for (size_t i = from; i < path_.size(); ++i) {
      if (distance_m(robot, path_[i]) >= min_distance_m &&
          !is_blocked(path_[i])) {
        return path_[i];
      }
    }
    return path_.back();
  }

  // Checks the straight line to target, where pure pursuit steers.
  template <typename IsBlocked>
  static bool is_blocked_toward(const Pose2d& robot, const Pose2d& target,
                                IsBlocked is_blocked) {
    const int steps =
        std::max(1, static_cast<int>(std::ceil(distance_m(robot, target) /
                                               kLineCheckStepM)));
    for (int i = 1; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      if (is_blocked(Pose2d{robot.x_m + t * (target.x_m - robot.x_m),
                            robot.y_m + t * (target.y_m - robot.y_m), 0.0})) {
        return true;
      }
    }
    return false;
  }

  // sent_turn_radps: the turn rate last sent, which the pose doesn't show yet.
  Velocity velocity_from(const Pose2d& robot_now, double sent_turn_radps,
                         double cruise_mps = kCruiseSpeedMps) {
    const Pose2d robot{robot_now.x_m, robot_now.y_m,
                       robot_now.yaw_rad + sent_turn_radps * kDriveLagS};
    if (phase_ == Phase::kDriving && has_arrived(robot)) {
      phase_ = Phase::kTurningToGoalHeading;
    }
    if (phase_ == Phase::kTurningToGoalHeading &&
        distance_m(robot, path_.back()) > kGoalToleranceM) {
      phase_ = Phase::kDriving;
    }
    if (phase_ == Phase::kTurningToGoalHeading &&
        is_facing_goal_heading(robot, sent_turn_radps)) {
      phase_ = Phase::kStopped;
    }
    switch (phase_) {
      case Phase::kDriving:
        return driving_velocity(robot, cruise_mps);
      case Phase::kTurningToGoalHeading:
        return turning_onto(goal_heading_error_rad(robot));
      case Phase::kStopped:
        break;
    }
    return {};
  }

 private:
  enum class Phase { kStopped, kDriving, kTurningToGoalHeading };

  Velocity driving_velocity(const Pose2d& robot, double cruise_mps) {
    const Pose2d& target = lookahead_point(robot);
    const double dx = target.x_m - robot.x_m;
    const double dy = target.y_m - robot.y_m;
    const double ahead_m =
        dx * std::cos(robot.yaw_rad) + dy * std::sin(robot.yaw_rad);
    const double left_m =
        -dx * std::sin(robot.yaw_rad) + dy * std::cos(robot.yaw_rad);
    const double bearing_rad = std::atan2(left_m, ahead_m);
    if (std::abs(bearing_rad) > kSpotTurnThresholdRad) {
      return turning_toward(bearing_rad);
    }
    // The arc through the robot and the target, tangent to its heading.
    const double curvature = 2.0 * left_m / (dx * dx + dy * dy);
    const double speed_mps = regulated_speed_mps(
        curvature, distance_m(robot, path_.back()), cruise_mps);
    return {speed_mps, speed_mps * curvature};
  }

  // Moves closest_index_ on; then the first point a lookahead away, else the
  // goal.
  const Pose2d& lookahead_point(const Pose2d& robot) {
    for (size_t i = closest_index_ + 1; i < path_.size(); ++i) {
      if (distance_m(robot, path_[i]) <
          distance_m(robot, path_[closest_index_])) {
        closest_index_ = i;
      }
    }
    for (size_t i = closest_index_; i < path_.size(); ++i) {
      if (distance_m(robot, path_[i]) >= kLookaheadM) {
        return path_[i];
      }
    }
    return path_.back();
  }

  static double regulated_speed_mps(double curvature, double goal_distance_m,
                                    double cruise_mps) {
    double speed_mps = cruise_mps;
    const double sharpness = std::abs(curvature) * kSlowTurnRadiusM;
    if (sharpness > 1.0) {
      speed_mps = std::max(kMinTurningSpeedMps, speed_mps / sharpness);
    }
    speed_mps = std::min(
        speed_mps,
        std::max(kMinApproachSpeedMps, stoppable_speed_mps(goal_distance_m)));
    // Near the goal the arc can tighten past turning at kMaxDrivingTurnRadps.
    return std::min(speed_mps, kMaxDrivingTurnRadps / std::abs(curvature));
  }

  // Solves v x lag + v^2 / (2 x braking) = distance_m.
  static double stoppable_speed_mps(double distance_m) {
    return kBrakingMps2 * (std::sqrt(kDriveLagS * kDriveLagS +
                                     2.0 * distance_m / kBrakingMps2) -
                           kDriveLagS);
  }

  // Beside or behind it, driving on would only circle back for it.
  bool has_arrived(const Pose2d& robot) const {
    const Pose2d& goal = path_.back();
    const double distance = distance_m(robot, goal);
    const double goal_ahead_m =
        (goal.x_m - robot.x_m) * std::cos(robot.yaw_rad) +
        (goal.y_m - robot.y_m) * std::sin(robot.yaw_rad);
    return distance < kArrivalDistanceM ||
           (distance < kGoalToleranceM && goal_ahead_m <= 0.0);
  }

  static Velocity turning_toward(double angle_rad) {
    return {0.0, std::copysign(kSpotTurnRadps, angle_rad)};
  }

  // Slows to stop at the angle.
  static Velocity turning_onto(double angle_rad) {
    const double stoppable_radps =
        std::sqrt(2.0 * kTurnBrakingRadps2 * std::abs(angle_rad));
    return {0.0, std::copysign(std::min(kSpotTurnRadps, stoppable_radps),
                               angle_rad)};
  }

  // Facing it now, and still facing it once the ramp has stopped the turn.
  bool is_facing_goal_heading(const Pose2d& robot,
                              double sent_turn_radps) const {
    const double stopping_turn_rad = sent_turn_radps *
                                     std::abs(sent_turn_radps) /
                                     (2.0 * VelocityRamp::kMaxTurnAccelRadps2);
    const double error_rad = goal_heading_error_rad(robot);
    return std::abs(error_rad) < kGoalYawToleranceRad &&
           std::abs(error_rad - stopping_turn_rad) < kGoalYawToleranceRad;
  }

  double goal_heading_error_rad(const Pose2d& robot) const {
    return std::remainder(path_.back().yaw_rad - robot.yaw_rad,
                          2.0 * std::numbers::pi);
  }

  static double distance_m(const Pose2d& a, const Pose2d& b) {
    return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
  }

  std::vector<Pose2d> path_;
  size_t closest_index_ = 0;
  Phase phase_ = Phase::kStopped;
};

}  // namespace robot_nav
