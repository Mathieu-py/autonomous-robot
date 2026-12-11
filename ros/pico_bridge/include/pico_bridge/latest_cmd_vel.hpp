#pragma once

#include <chrono>

#include "pico_bridge/drive_kinematics.hpp"

namespace pico_bridge {

// The last /cmd_vel, or zero once it's older than the timeout.
class LatestCmdVel {
 public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit LatestCmdVel(std::chrono::steady_clock::duration timeout)
      : timeout_(timeout) {}

  void record(const Velocity& velocity, TimePoint now) {
    last_ = velocity;
    last_time_ = now;
  }

  Velocity current(TimePoint now) const {
    const bool is_fresh = now - last_time_ <= timeout_;
    return is_fresh ? last_ : Velocity{0.0, 0.0};
  }

 private:
  std::chrono::steady_clock::duration timeout_;
  Velocity last_{0.0, 0.0};
  TimePoint last_time_{};
};

}  // namespace pico_bridge
