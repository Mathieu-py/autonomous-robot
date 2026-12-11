#pragma once

#include <chrono>

namespace pico_bridge {

// As in /cmd_vel: turn rate counterclockwise positive.
struct RobotSpeed {
  double linear_mps;
  double angular_radps;
};

// The last /cmd_vel, or zero once it's older than the timeout.
class LatestCmdVel {
 public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit LatestCmdVel(std::chrono::steady_clock::duration timeout)
      : timeout_(timeout) {}

  void record(const RobotSpeed& speed, TimePoint now) {
    last_ = speed;
    last_time_ = now;
  }

  RobotSpeed current(TimePoint now) const {
    const bool is_fresh = now - last_time_ <= timeout_;
    return is_fresh ? last_ : RobotSpeed{0.0, 0.0};
  }

 private:
  std::chrono::steady_clock::duration timeout_;
  RobotSpeed last_{0.0, 0.0};
  TimePoint last_time_{};
};

}  // namespace pico_bridge
