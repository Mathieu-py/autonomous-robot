#pragma once

#include <cmath>

#include "robot_nav/geometry.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav/velocity_ramp.hpp"

// At the goal, waits for SLAM to match a scan taken standing still, then creeps
// the last centimetres, forward or back.
namespace robot_nav {

class GoalSettler {
 public:
  // SLAM matches a scan every 0.5 s (localization.yaml), in about 0.1 s.
  static constexpr double kSettleTimeS = 1.0;
  // Outside this range it stays put: near enough, or the pose has jumped.
  static constexpr double kMinCreepM = 0.01;
  static constexpr double kMaxCreepM = PathFollower::kGoalToleranceM;
  static constexpr double kCreepSpeedMps = PathFollower::kMinApproachSpeedMps;
  // How far the drive's lag and the ramp carry it after it stops creeping.
  static constexpr double kStoppingDistanceM =
      kCreepSpeedMps * PathFollower::kDriveLagS +
      kCreepSpeedMps * kCreepSpeedMps / (2.0 * VelocityRamp::kMaxAccelMps2);
  // Twice as long as it should take, in case the wheels don't turn.
  static constexpr double kMaxCreepTimeS = 2.0 * kMaxCreepM / kCreepSpeedMps;

  void start(const Pose2d& goal) {
    goal_ = goal;
    phase_ = Phase::kSettling;
    seconds_ = 0.0;
  }

  bool is_active() const { return phase_ != Phase::kIdle; }

  bool is_creeping() const { return phase_ == Phase::kCreeping; }

  void finish() { phase_ = Phase::kIdle; }

  // x ahead of the robot, y to its left.
  Point2d goal_from(const Pose2d& robot) const {
    return point_relative_to(robot, {goal_.x_m, goal_.y_m});
  }

  Velocity velocity(const Pose2d& robot, double period_s) {
    seconds_ += period_s;
    const double ahead_m = goal_from(robot).x_m;
    if (phase_ == Phase::kSettling && seconds_ >= kSettleTimeS) {
      const bool should_creep =
          std::abs(ahead_m) > kMinCreepM && std::abs(ahead_m) <= kMaxCreepM;
      phase_ = should_creep ? Phase::kCreeping : Phase::kIdle;
      direction_ = std::copysign(1.0, ahead_m);
      seconds_ = 0.0;
    }
    if (phase_ == Phase::kCreeping &&
        (direction_ * ahead_m <= kStoppingDistanceM ||
         seconds_ > kMaxCreepTimeS)) {
      phase_ = Phase::kIdle;
    }
    if (phase_ == Phase::kCreeping) {
      return {direction_ * kCreepSpeedMps, 0.0};
    }
    return {};
  }

 private:
  enum class Phase { kIdle, kSettling, kCreeping };

  Pose2d goal_{0.0, 0.0, 0.0};
  Phase phase_ = Phase::kIdle;
  double seconds_ = 0.0;
  double direction_ = 1.0;  // forward, or -1 back
};

}  // namespace robot_nav
