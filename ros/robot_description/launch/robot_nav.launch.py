"""Our own planner and follower, milestone 4's stack: A* on the saved map to
each /goal_pose, then pure pursuit along the path to /cmd_vel. Start
robot.launch.py (or its service) and localization.launch.py first, or
sim.launch.py on the laptop; not alongside nav2.launch.py, as both answer
/goal_pose and drive. Send goals from RViz's "2D Goal Pose" or
tools/goal_runs.py."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="robot_nav", executable="planner_node"),
        Node(package="robot_nav", executable="follower_node"),
    ])
