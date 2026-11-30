"""The robot in Nav2's loopback simulator, on the laptop: it drives by /cmd_vel
on a saved map and sees the map's walls, starting on the map's origin, the
start mark. It publishes map -> odom -> base_link in place of localization
and the EKF, so nav2.launch.py and our planner run on it as on the robot.
Laptop only, on its own ROS_DOMAIN_ID; needs ros-jazzy-nav2-loopback-sim
and ros-jazzy-nav2-map-server."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import (Command, EnvironmentVariable,
                                  LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

ON_THE_START_MARK = "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}"


def generate_launch_description():
    share = FindPackageShare("robot_description")
    urdf = Command(["xacro ", PathJoinSubstitution([share, "urdf", "robot.urdf.xacro"])])

    return LaunchDescription([
        # The map image, without its .yaml extension, as localization.launch.py's.
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution(
            [EnvironmentVariable("HOME"), "maps", "room"])),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}]),
        Node(package="nav2_map_server", executable="map_server",
             parameters=[{"yaml_filename": [LaunchConfiguration("map"), ".yaml"]}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_map",
             parameters=[{"autostart": True, "node_names": ["map_server"]}]),
        Node(package="nav2_loopback_sim", executable="loopback_simulator",
             parameters=[{"base_frame_id": "base_link", "scan_frame_id": "laser",
                          "publish_clock": False, "scan_range_max": 12.0}],
             remappings=[("odom", "ekf/odom")]),
        # Late enough that the simulator has found the LiDAR's frame: it stops
        # looking at its first pose, and without it publishes no scans.
        TimerAction(period=3.0, actions=[ExecuteProcess(cmd=[
            "ros2", "topic", "pub", "--times", "3", "--rate", "1", "/initialpose",
            "geometry_msgs/msg/PoseWithCovarianceStamped", ON_THE_START_MARK])]),
    ])
