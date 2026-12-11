#include "robot_nav/ros_conversions.hpp"

#include <gtest/gtest.h>

#include <numbers>

using robot_nav::Pose2d;
using robot_nav::pose_from;
using robot_nav::pose_msg;
using robot_nav::quaternion_from_yaw;
using robot_nav::yaw_rad_from;

TEST(RosConversions, YawSurvivesAQuaternionBothWaysRound) {
  for (const double yaw_rad : {0.0, 1.0, -2.5, std::numbers::pi}) {
    EXPECT_NEAR(yaw_rad_from(quaternion_from_yaw(yaw_rad)), yaw_rad, 1e-12)
        << yaw_rad;
  }
}

TEST(RosConversions, PoseSurvivesAMessageBothWaysRound) {
  const Pose2d pose = pose_from(pose_msg({1.5, -2.0, 0.7}));
  EXPECT_DOUBLE_EQ(pose.x_m, 1.5);
  EXPECT_DOUBLE_EQ(pose.y_m, -2.0);
  EXPECT_NEAR(pose.yaw_rad, 0.7, 1e-12);
}

TEST(RosConversions, TransformGivesThePoseOfItsChild) {
  geometry_msgs::msg::Transform transform;
  transform.translation.x = 0.1;
  transform.translation.y = -0.2;
  transform.rotation = quaternion_from_yaw(std::numbers::pi / 2);
  const Pose2d pose = pose_from(transform);
  EXPECT_DOUBLE_EQ(pose.x_m, 0.1);
  EXPECT_DOUBLE_EQ(pose.y_m, -0.2);
  EXPECT_NEAR(pose.yaw_rad, std::numbers::pi / 2, 1e-12);
}
