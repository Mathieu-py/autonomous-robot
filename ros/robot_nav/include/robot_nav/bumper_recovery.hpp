#pragma once

#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/velocity_ramp.hpp"

// After the bumper stops the robot on something the LiDAR can't see: back
// straight up, slowly, which is all the Pico allows while it's stopped, then
// zero, which clears the Pico's stop once the bumper is free. How far it's
// backed is measured by odometry: the map pose jumps when SLAM or localization
// corrects it. The hit is remembered on the map, as points just past the
// bumper's front, for the local planner to go round. No ROS.
namespace robot_nav {

class BumperRecovery {
 public:
  // Leaves twice the local planner's 10 cm of room between the bumper and the
  // hit.
  static constexpr double kBackUpM = 0.20;
  static constexpr double kBackUpSpeedMps = 0.08;  // under the Pico's 0.5 rev/s
  static constexpr double kMaxBackUpS = 4.0;
  // For the Pico to clear its stop after the zeros.
  static constexpr double kMaxWaitS = 2.0;
  // Just past the bumper's front edge (R 0.127), across the arc it touched
  // with.
  static constexpr double kHitRadiusM = 0.147;
  static constexpr double kHitHalfAngleRad = 0.7;
  static constexpr int kHitPoints = 9;

  void start(const Pose2d& robot_on_map, const Pose2d& robot_by_odometry) {
    hit_pose_ = robot_on_map;
    backing_from_ = robot_by_odometry;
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

  Velocity velocity(const Pose2d& robot_by_odometry, double period_s) {
    seconds_ += period_s;
    if (phase_ == Phase::kBackingUp &&
        (has_backed_up(robot_by_odometry) || seconds_ >= kMaxBackUpS)) {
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
      points.push_back(
          point_from(hit_pose_, {kHitRadiusM * std::cos(angle_rad),
                                 kHitRadiusM * std::sin(angle_rad)}));
    }
    return points;
  }

 private:
  enum class Phase { kIdle, kBackingUp, kWaitingForClear, kGivenUp };

  bool has_backed_up(const Pose2d& robot_by_odometry) const {
    return std::hypot(robot_by_odometry.x_m - backing_from_.x_m,
                      robot_by_odometry.y_m - backing_from_.y_m) >= kBackUpM;
  }

  Pose2d hit_pose_{0.0, 0.0, 0.0};      // on the map
  Pose2d backing_from_{0.0, 0.0, 0.0};  // by odometry
  Phase phase_ = Phase::kIdle;
  double seconds_ = 0.0;
};

}  // namespace robot_nav
