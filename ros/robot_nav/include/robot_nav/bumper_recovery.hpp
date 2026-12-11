#pragma once

#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/local_planner.hpp"
#include "robot_nav/velocity_ramp.hpp"

// After a bumper hit: backs straight up, then sends zeros, which clear the
// Pico's stop once the bumper is free. Measures by odometry, as the map pose
// jumps.
namespace robot_nav {

class BumperRecovery {
 public:
  static constexpr double kBackUpDistanceM =
      2.0 * LocalPlanner::kPreferredClearanceM;
  // Under the Pico's 0.5 rev/s limit.
  static constexpr double kBackUpSpeedMps = 0.08;
  static constexpr double kMaxBackUpTimeS = 4.0;
  static constexpr double kMaxClearWaitS = 2.0;
  // The hit, as an arc of points this far past the bumper's edge.
  static constexpr double kHitPastBumperM = 0.02;
  static constexpr double kHitArcHalfAngleRad = 0.7;
  static constexpr int kHitArcPoints = 9;

  explicit BumperRecovery(double robot_radius_m)
      : hit_arc_radius_m_(robot_radius_m + kHitPastBumperM) {}

  void start(const Pose2d& robot_on_map, const Pose2d& robot_by_odometry) {
    hit_pose_ = robot_on_map;
    backing_from_ = robot_by_odometry;
    phase_ = Phase::kBackingUp;
    seconds_ = 0.0;
  }

  bool is_active() const {
    return phase_ == Phase::kBackingUp || phase_ == Phase::kWaitingForClear;
  }

  // The Pico is still stopped, so the bumper is still pressed.
  bool has_given_up() const { return phase_ == Phase::kGivenUp; }

  void finish() { phase_ = Phase::kIdle; }

  Velocity velocity(const Pose2d& robot_by_odometry, double period_s) {
    seconds_ += period_s;
    if (phase_ == Phase::kBackingUp &&
        (has_backed_up(robot_by_odometry) || seconds_ >= kMaxBackUpTimeS)) {
      phase_ = Phase::kWaitingForClear;
      seconds_ = 0.0;
    }
    if (phase_ == Phase::kBackingUp) {
      return {-kBackUpSpeedMps, 0.0};
    }
    if (phase_ == Phase::kWaitingForClear && seconds_ > kMaxClearWaitS) {
      phase_ = Phase::kGivenUp;
    }
    return {};
  }

  // In the map frame.
  std::vector<Point2d> hit_points() const {
    std::vector<Point2d> points;
    for (int i = 0; i < kHitArcPoints; ++i) {
      const double angle_rad =
          kHitArcHalfAngleRad * (2.0 * i / (kHitArcPoints - 1) - 1.0);
      points.push_back(
          point_from(hit_pose_, {hit_arc_radius_m_ * std::cos(angle_rad),
                                 hit_arc_radius_m_ * std::sin(angle_rad)}));
    }
    return points;
  }

 private:
  enum class Phase { kIdle, kBackingUp, kWaitingForClear, kGivenUp };

  bool has_backed_up(const Pose2d& robot_by_odometry) const {
    return std::hypot(robot_by_odometry.x_m - backing_from_.x_m,
                      robot_by_odometry.y_m - backing_from_.y_m) >=
           kBackUpDistanceM;
  }

  double hit_arc_radius_m_;
  Pose2d hit_pose_{0.0, 0.0, 0.0};      // on the map
  Pose2d backing_from_{0.0, 0.0, 0.0};  // by odometry
  Phase phase_ = Phase::kIdle;
  double seconds_ = 0.0;
};

}  // namespace robot_nav
