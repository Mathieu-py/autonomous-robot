"""Our own planner, follower and safety stop. Start robot.launch.py (or its
service) and localization.launch.py first, or sim.launch.py on the laptop; not
alongside nav2.launch.py, as both drive. explore:=true explores instead, on
SLAM Toolbox's map (slam.launch.py, or sim.launch.py explore:=true)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

INFLATION_RADIUS_M = 0.35  # as nav2.yaml's costmaps


def generate_launch_description():
    robot_config = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "config", "robot.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("explore", default_value="false"),
        Node(package="robot_nav", executable="planner_node",
             parameters=[robot_config,
                         {"inflation_radius_m": INFLATION_RADIUS_M,
                          "explore": ParameterValue(LaunchConfiguration("explore"),
                                                    value_type=bool)}]),
        Node(package="robot_nav", executable="follower_node", parameters=[robot_config]),
        Node(package="robot_nav", executable="safety_stop_node", parameters=[robot_config]),
    ])
