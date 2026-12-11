cmake_minimum_required(VERSION 3.16)
project(robot_nav)

# Optimised by default: several times faster on the Pi.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)
include_directories(include)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node PRIVATE
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${visualization_msgs_TARGETS})

add_executable(follower_node src/follower_node.cpp)
target_link_libraries(follower_node PRIVATE
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${builtin_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})

add_executable(safety_stop_node src/safety_stop_node.cpp)
target_link_libraries(safety_stop_node PRIVATE
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${builtin_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

install(TARGETS planner_node follower_node safety_stop_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(geometry_test test/geometry_test.cpp)
  ament_add_gtest(ros_conversions_test test/ros_conversions_test.cpp)
  target_link_libraries(ros_conversions_test ${geometry_msgs_TARGETS})
  ament_add_gtest(cost_grid_test test/cost_grid_test.cpp)
  ament_add_gtest(a_star_test test/a_star_test.cpp)
  ament_add_gtest(frontiers_test test/frontiers_test.cpp)
  ament_add_gtest(explorer_test test/explorer_test.cpp)
  ament_add_gtest(path_follower_test test/path_follower_test.cpp)
  ament_add_gtest(local_planner_test test/local_planner_test.cpp)
  ament_add_gtest(safety_stop_test test/safety_stop_test.cpp)
  ament_add_gtest(bumper_recovery_test test/bumper_recovery_test.cpp)
  ament_add_gtest(goal_settler_test test/goal_settler_test.cpp)
  ament_add_gtest(velocity_ramp_test test/velocity_ramp_test.cpp)
endif()

ament_package()
