#pragma once

#include <cmath>

#include "robot_nav/geometry.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav/velocity_ramp.hpp"

// Stopped at the goal, the robot's map pose still rests on a scan SLAM matched
// while driving, about 2 cm out (replays of 8 December 2026's runs), until it
// matches one taken standing still. So it waits for that, then creeps once,
// slowly, straight along its heading to the goal: forward or back. No ROS.
namespace robot_nav {

class GoalSettler {
 public:
  // SLAM matches a scan every 0.5 s (localization.yaml), in about 0.1 s.
  static constexpr double kSettleS = 1.0;
  // Nearer the goal than this along the heading, it stays put; further than
  // kMaxCreepM, the pose jumped for some other reason, and it stays put too.
  static constexpr double kCreepFromM = 0.01;
  static constexpr double kMaxCreepM = PathFollower::kGoalToleranceM;
  static constexpr double kCreepSpeedMps = PathFollower::kMinApproachSpeedMps;
  // What the drive's lag and the ramp's stop add once it stops creeping.
  static constexpr double kStopShortM =
      kCreepSpeedMps * PathFollower::kDriveLagS +
      kCreepSpeedMps * kCreepSpeedMps / (2.0 * VelocityRamp::kAccelMps2);
  // Twice the time kMaxCreepM takes, in case the wheels don't turn.
  static constexpr double kMaxCreepS = 2.0 * kMaxCreepM / kCreepSpeedMps;

  void start(const Pose2d& goal) {
    goal_ = goal;
    phase_ = Phase::kSettling;
    seconds_ = 0.0;
  }

  bool is_active() const { return phase_ != Phase::kIdle; }

  bool is_creeping() const { return phase_ == Phase::kCreeping; }

  // A new path came, or the Pico stopped the motors.
  void finish() { phase_ = Phase::kIdle; }

  // The goal from the robot: x ahead of it, y to its left.
  Point2d goal_from(const Pose2d& robot) const {
    return point_relative_to(robot, {goal_.x_m, goal_.y_m});
  }

  Velocity velocity(const Pose2d& robot, double period_s) {
    seconds_ += period_s;
    const double ahead_m = goal_from(robot).x_m;
    if (phase_ == Phase::kSettling && seconds_ >= kSettleS) {
      const bool should_creep =
          std::abs(ahead_m) > kCreepFromM && std::abs(ahead_m) <= kMaxCreepM;
      phase_ = should_creep ? Phase::kCreeping : Phase::kIdle;
      direction_ = std::copysign(1.0, ahead_m);
      seconds_ = 0.0;
    }
    if (phase_ == Phase::kCreeping &&
        (direction_ * ahead_m <= kStopShortM || seconds_ > kMaxCreepS)) {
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
