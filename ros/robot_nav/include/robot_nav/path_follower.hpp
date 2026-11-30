#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <utility>
#include <vector>

#include "robot_nav/velocity_ramp.hpp"

// Pure pursuit along a path to its last pose, with nav2.yaml's Regulated Pure
// Pursuit settings: turns on the spot to face the path, steers toward a point
// a lookahead ahead on it, slows on sharp turns and near the goal, then turns
// to the goal's heading. Turn rates stay under 1.5 rad/s by construction:
// 0.2 + 1.5 x 0.085 = 0.33 <= 0.46 m/s, robot.yaml's wheel limit. No ROS.
namespace robot_nav {

struct Pose2d {
  double x_m;
  double y_m;
  double yaw_rad;
};

class PathFollower {
 public:
  static constexpr double kCruiseSpeedMps = 0.2;
  static constexpr double kLookaheadM = 0.4;
  // Turns tighter than this radius are slower, down to kMinTurningSpeedMps.
  static constexpr double kSlowTurnRadiusM = 0.5;
  static constexpr double kMinTurningSpeedMps = 0.1;
  // Nearer the goal than this is slower, down to kMinApproachSpeedMps.
  static constexpr double kApproachM = 0.4;
  static constexpr double kMinApproachSpeedMps = 0.05;
  // Facing further from the path than this, it turns on the spot.
  static constexpr double kTurnOnTheSpotRad = 0.785;
  static constexpr double kTurnRadps = 1.0;
  // As nav2.yaml's goal checker.
  static constexpr double kGoalToleranceM = 0.05;
  static constexpr double kGoalYawToleranceRad = 0.25;

  // An empty path stops the robot.
  void follow(std::vector<Pose2d> path) {
    path_ = std::move(path);
    closest_ = 0;
    phase_ = path_.empty() ? Phase::kStopped : Phase::kDriving;
  }

  bool is_stopped() const { return phase_ == Phase::kStopped; }

  // Zero once stopped: no path, or at the goal facing its heading.
  Velocity velocity_from(const Pose2d& robot) {
    if (phase_ == Phase::kDriving &&
        distance_m(robot, path_.back()) < kGoalToleranceM) {
      phase_ = Phase::kTurningToGoalHeading;  // held, though it drifts off
    }
    if (phase_ == Phase::kTurningToGoalHeading &&
        std::abs(goal_heading_error_rad(robot)) < kGoalYawToleranceRad) {
      phase_ = Phase::kStopped;
    }
    switch (phase_) {
      case Phase::kDriving:
        return driving_velocity(robot);
      case Phase::kTurningToGoalHeading:
        return goal_heading_velocity(robot);
      case Phase::kStopped:
        break;
    }
    return {};
  }

 private:
  enum class Phase { kStopped, kDriving, kTurningToGoalHeading };

  Velocity driving_velocity(const Pose2d& robot) {
    const Pose2d& target = lookahead_point(robot);
    const double dx = target.x_m - robot.x_m;
    const double dy = target.y_m - robot.y_m;
    const double ahead_m =
        dx * std::cos(robot.yaw_rad) + dy * std::sin(robot.yaw_rad);
    const double left_m =
        -dx * std::sin(robot.yaw_rad) + dy * std::cos(robot.yaw_rad);
    const double bearing_rad = std::atan2(left_m, ahead_m);
    if (std::abs(bearing_rad) > kTurnOnTheSpotRad) {
      return {0.0, std::copysign(kTurnRadps, bearing_rad)};
    }
    // The arc through the robot and the target, tangent to its heading.
    const double curvature = 2.0 * left_m / (dx * dx + dy * dy);
    const double speed_mps =
        regulated_speed_mps(curvature, distance_m(robot, path_.back()));
    return {speed_mps, speed_mps * curvature};
  }

  // The first point a lookahead away, past the closest so far; else the goal.
  const Pose2d& lookahead_point(const Pose2d& robot) {
    for (size_t i = closest_ + 1; i < path_.size(); ++i) {
      if (distance_m(robot, path_[i]) < distance_m(robot, path_[closest_])) {
        closest_ = i;
      }
    }
    for (size_t i = closest_; i < path_.size(); ++i) {
      if (distance_m(robot, path_[i]) >= kLookaheadM) {
        return path_[i];
      }
    }
    return path_.back();
  }

  static double regulated_speed_mps(double curvature, double goal_distance_m) {
    double speed_mps = kCruiseSpeedMps;
    const double sharpness = std::abs(curvature) * kSlowTurnRadiusM;
    if (sharpness > 1.0) {
      speed_mps = std::max(kMinTurningSpeedMps, speed_mps / sharpness);
    }
    if (goal_distance_m < kApproachM) {
      speed_mps = std::min(
          speed_mps, std::max(kMinApproachSpeedMps,
                              kCruiseSpeedMps * goal_distance_m / kApproachM));
    }
    return speed_mps;
  }

  // On the spot, as fast as it can turn and still stop by the goal's heading.
  Velocity goal_heading_velocity(const Pose2d& robot) const {
    const double error_rad = goal_heading_error_rad(robot);
    const double stoppable_radps =
        std::sqrt(2.0 * VelocityRamp::kTurnAccelRadps2 * std::abs(error_rad));
    return {0.0,
            std::copysign(std::min(kTurnRadps, stoppable_radps), error_rad)};
  }

  double goal_heading_error_rad(const Pose2d& robot) const {
    return std::remainder(path_.back().yaw_rad - robot.yaw_rad,
                          2.0 * std::numbers::pi);
  }

  static double distance_m(const Pose2d& a, const Pose2d& b) {
    return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
  }

  std::vector<Pose2d> path_;
  size_t closest_ = 0;
  Phase phase_ = Phase::kStopped;
};

}  // namespace robot_nav
