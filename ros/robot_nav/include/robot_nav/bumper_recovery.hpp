#pragma once

#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/velocity_ramp.hpp"

// After the bumper stops the robot on something the LiDAR can't see: back
// straight up a little, slowly, which is all the Pico allows while it's
// pressed, then zero, which clears the Pico's stop once the bumper is free. The
// hit is remembered as points just past the bumper's front, for the local
// planner to go round. No ROS.
namespace robot_nav {

class BumperRecovery {
 public:
  static constexpr double kBackUpM = 0.10;
  static constexpr double kBackUpSpeedMps = 0.08;  // under the Pico's 0.5 rev/s
  static constexpr double kMaxBackUpS = 3.0;
  // For the Pico to clear its stop after the zeros.
  static constexpr double kMaxWaitS = 2.0;
  // Just past the bumper's front edge (R 0.127), across the arc it touched with.
  static constexpr double kHitRadiusM = 0.147;
  static constexpr double kHitHalfAngleRad = 0.7;
  static constexpr int kHitPoints = 9;

  void start(const Pose2d& robot) {
    hit_pose_ = robot;
    phase_ = Phase::kBackingUp;
    seconds_ = 0.0;
  }

  bool is_active() const {
    return phase_ == Phase::kBackingUp || phase_ == Phase::kWaitingForClear;
  }

  // Still stopped kMaxWaitS after the zeros: the bumper is still pressed.
  bool has_given_up() const { return phase_ == Phase::kGivenUp; }

  // The Pico cleared its stop, or the path ended.
  void finish() { phase_ = Phase::kIdle; }

  Velocity velocity(const Pose2d& robot, double period_s) {
    seconds_ += period_s;
    if (phase_ == Phase::kBackingUp && (has_backed_up(robot) || seconds_ >= kMaxBackUpS)) {
      phase_ = Phase::kWaitingForClear;
      seconds_ = 0.0;
    }
    if (phase_ == Phase::kBackingUp) {
      return {-kBackUpSpeedMps, 0.0};
    }
    if (phase_ == Phase::kWaitingForClear && seconds_ > kMaxWaitS) {
      phase_ = Phase::kGivenUp;
    }
    return {};
  }

  // In the map frame, along the bumper's front where it hit.
  std::vector<Point2d> hit_points() const {
    std::vector<Point2d> points;
    for (int i = 0; i < kHitPoints; ++i) {
      const double angle_rad =
          kHitHalfAngleRad * (2.0 * i / (kHitPoints - 1) - 1.0);
      points.push_back(point_from(hit_pose_, {kHitRadiusM * std::cos(angle_rad),
                                              kHitRadiusM * std::sin(angle_rad)}));
    }
    return points;
  }

 private:
  enum class Phase { kIdle, kBackingUp, kWaitingForClear, kGivenUp };

  bool has_backed_up(const Pose2d& robot) const {
    return std::hypot(robot.x_m - hit_pose_.x_m, robot.y_m - hit_pose_.y_m) >= kBackUpM;
  }

  Pose2d hit_pose_{0.0, 0.0, 0.0};
  Phase phase_ = Phase::kIdle;
  double seconds_ = 0.0;
};

}  // namespace robot_nav
