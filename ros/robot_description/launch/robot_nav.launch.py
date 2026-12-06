"""Our own planner, follower and safety stop: A* on the saved map to each
/goal_pose, then pure pursuit along the path, going round what the LiDAR sees,
to cmd_vel_nav, which the safety stop guards on its way to /cmd_vel. Start
robot.launch.py (or its service) and localization.launch.py first, or
sim.launch.py on the laptop; not alongside nav2.launch.py, as both answer
/goal_pose and drive. Send goals from RViz's "2D Goal Pose" or
tools/goal_runs.py."""
from launch import LaunchDescription
from launch_ros.actions import Node

# As nav2.yaml's costmaps: the bumper's outer radius, and the clearance kept from walls.
ROBOT_RADIUS_M = 0.127
INFLATION_RADIUS_M = 0.35


def generate_launch_description():
    return LaunchDescription([
        Node(package="robot_nav", executable="planner_node",
             parameters=[{"robot_radius_m": ROBOT_RADIUS_M,
                          "inflation_radius_m": INFLATION_RADIUS_M}]),
        Node(package="robot_nav", executable="follower_node",
             parameters=[{"robot_radius_m": ROBOT_RADIUS_M}]),
        Node(package="robot_nav", executable="safety_stop_node",
             parameters=[{"robot_radius_m": ROBOT_RADIUS_M}]),
    ])
