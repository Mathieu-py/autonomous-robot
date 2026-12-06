"""Nav2 planning and driving to goals on the map, the yardstick for our own
planner and follower: config/nav2.yaml. Start robot.launch.py (or its
service) and localization.launch.py first. Send goals from RViz's
"2D Goal Pose" or tools/goal_runs.py."""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NAV2_NODES = ["controller_server", "planner_server", "behavior_server",
              "velocity_smoother", "collision_monitor", "bt_navigator"]


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "config", "nav2.yaml"])
    # The controller and recoveries go through the velocity smoother, then the
    # collision monitor, to /cmd_vel.
    to_smoother = [("cmd_vel", "cmd_vel_nav")]

    return LaunchDescription([
        Node(package="nav2_controller", executable="controller_server",
             parameters=[params], remappings=to_smoother),
        Node(package="nav2_planner", executable="planner_server",
             parameters=[params]),
        Node(package="nav2_behaviors", executable="behavior_server",
             parameters=[params], remappings=to_smoother),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother",
             parameters=[params], remappings=to_smoother),
        Node(package="nav2_collision_monitor", executable="collision_monitor",
             parameters=[params]),
        Node(package="nav2_bt_navigator", executable="bt_navigator",
             parameters=[params]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation",
             parameters=[{"autostart": True, "node_names": NAV2_NODES}]),
    ])
