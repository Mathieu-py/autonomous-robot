#include "pico_bridge/latest_cmd_vel.hpp"

#include <gtest/gtest.h>

#include <chrono>

using namespace std::chrono_literals;
using pico_bridge::LatestCmdVel;

namespace {

const LatestCmdVel::TimePoint kStartTime{100s};

TEST(LatestCmdVel, IsZeroBeforeTheFirstCommand) {
  const LatestCmdVel latest(1s);
  EXPECT_EQ(latest.current(kStartTime).linear_mps, 0.0);
}

TEST(LatestCmdVel, ZeroesAStaleCommand) {
  LatestCmdVel latest(1s);
  latest.record({0.1, 0.5}, kStartTime);
  EXPECT_EQ(latest.current(kStartTime + 1s).linear_mps, 0.1);
  EXPECT_EQ(latest.current(kStartTime + 1s).angular_radps, 0.5);
  EXPECT_EQ(latest.current(kStartTime + 1001ms).linear_mps, 0.0);
  EXPECT_EQ(latest.current(kStartTime + 1001ms).angular_radps, 0.0);
}

}  // namespace
