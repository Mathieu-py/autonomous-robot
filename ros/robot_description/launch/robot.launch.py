"""The robot's frames, wheel odometry, two EKFs side by side (robot_localization's
and ours, which publishes the odom -> base_link transform) and the LiDAR, its
scans re-stamped to when they were taken (scripts/scan_restamp.py). pico_bridge
runs separately, as a service. A node that dies restarts."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (Command, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("robot_description")
    urdf = Command(["xacro ", PathJoinSubstitution([share, "urdf", "robot.urdf.xacro"])])
    drive_config = PathJoinSubstitution([share, "config", "robot.yaml"])
    robot_localization_config = PathJoinSubstitution(
        [share, "config", "robot_localization.yaml"])
    respawn = {"respawn": True, "respawn_delay": 2.0}
    lidar_params = {"serial_port": "/dev/lidar", "serial_baudrate": 460800,
                    "frame_id": "laser", "scan_mode": "Standard",
                    # A fixed number of points per scan, which SLAM Toolbox needs.
                    "angle_compensate": True}

    return LaunchDescription([
        # true when replaying a recording with `ros2 bag play --clock`.
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        # false when replaying a recording, or with no LiDAR plugged in.
        DeclareLaunchArgument("lidar", default_value="true"),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}],
             **respawn),
        Node(package="wheel_odometry", executable="wheel_odometry_node",
             parameters=[drive_config], **respawn),
        Node(package="robot_localization", executable="ekf_node",
             name="ekf_filter_node", parameters=[robot_localization_config], **respawn),
        Node(package="robot_ekf", executable="robot_ekf_node", **respawn),
        Node(package="sllidar_ros2", executable="sllidar_node", parameters=[lidar_params],
             remappings=[("scan", "scan_raw")],
             condition=IfCondition(LaunchConfiguration("lidar")), **respawn),
        Node(package="robot_description", executable="scan_restamp.py",
             parameters=[{"offset_s": 0.08}],
             condition=IfCondition(LaunchConfiguration("lidar")), **respawn),
    ])
