#include "robot_nav/velocity_ramp.hpp"

#include <gtest/gtest.h>

using robot_nav::Velocity;
using robot_nav::VelocityRamp;

namespace {
constexpr double kPeriodS = 0.05;
}  // namespace

TEST(VelocityRamp, SpeedsUpAtTheAccelerationLimits) {
  VelocityRamp ramp;
  const Velocity first = ramp.step_toward({0.2, 1.0}, kPeriodS);
  EXPECT_DOUBLE_EQ(first.speed_mps, 0.025);
  EXPECT_DOUBLE_EQ(first.turn_radps, 0.2);
}

TEST(VelocityRamp, SettlesOnTheTargetWithoutOvershoot) {
  VelocityRamp ramp;
  for (int i = 0; i < 20; ++i) {
    ramp.step_toward({0.2, -0.5}, kPeriodS);
  }
  EXPECT_EQ(ramp.current(), (Velocity{0.2, -0.5}));
}

TEST(VelocityRamp, SlowsDownAtTheSameLimits) {
  VelocityRamp ramp;
  for (int i = 0; i < 20; ++i) {
    ramp.step_toward({0.2, 1.0}, kPeriodS);
  }
  const Velocity slowing = ramp.step_toward({}, kPeriodS);
  EXPECT_DOUBLE_EQ(slowing.speed_mps, 0.175);
  EXPECT_DOUBLE_EQ(slowing.turn_radps, 0.8);
}

TEST(VelocityRamp, StartsFromAGivenVelocity) {
  VelocityRamp ramp({0.2, 0.0});
  EXPECT_DOUBLE_EQ(ramp.step_toward({}, kPeriodS).speed_mps, 0.175);
}
