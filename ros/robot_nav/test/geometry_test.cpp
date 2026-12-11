#include "robot_nav/geometry.hpp"

#include <gtest/gtest.h>

#include <numbers>

using robot_nav::is_same_goal;
using robot_nav::Pose2d;

namespace {

constexpr Pose2d kGoal{1.0, 2.0, 0.5};

}  // namespace

TEST(IsSameGoal, AllowsForRounding) {
  EXPECT_TRUE(is_same_goal(kGoal, {1.01, 1.99, 0.51}));
}

TEST(IsSameGoal, DiffersWhenFurtherApart) {
  EXPECT_FALSE(is_same_goal(kGoal, {1.03, 2.0, 0.5}));
}

TEST(IsSameGoal, DiffersWhenFacingAnotherWay) {
  EXPECT_FALSE(is_same_goal(kGoal, {1.0, 2.0, 0.53}));
}

TEST(IsSameGoal, HoldsEitherSideOfHalfATurn) {
  EXPECT_TRUE(is_same_goal({1.0, 2.0, std::numbers::pi - 0.005},
                           {1.0, 2.0, -std::numbers::pi + 0.005}));
}
