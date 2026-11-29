"""SLAM Toolbox localizing on a saved pose graph, with our frames and the
LiDAR's range from config/localization.yaml. Start robot.launch.py (or its
service) first, and not alongside slam.launch.py: both publish map -> odom."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    localization_launch = PathJoinSubstitution(
        [FindPackageShare("slam_toolbox"), "launch", "localization_launch.py"])
    localization_config = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "config", "localization.yaml"])

    return LaunchDescription([
        # The saved pose graph, without its .posegraph and .data extensions.
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution(
            [EnvironmentVariable("HOME"), "maps", "room"])),
        # SLAM Toolbox's own launch defaults to simulation time; the robot isn't.
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        SetParameter(name="map_file_name", value=LaunchConfiguration("map")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={"slam_params_file": localization_config,
                              "use_sim_time": LaunchConfiguration("use_sim_time")}.items()),
    ])
