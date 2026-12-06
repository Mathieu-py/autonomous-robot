"""The robot in Nav2's loopback simulator, on the laptop: it drives by /cmd_vel
on a saved map and sees the map's walls, starting on the map's origin, the
start mark. It publishes map -> odom -> base_link in place of localization
and the EKF, so nav2.launch.py and our planner run on it as on the robot.
sim_map:=<path> gives the simulator's LiDAR a different map, such as one with a
box drawn in by tools/add_box.py, while the planners keep map's on /map; RViz
can show it on /sim_map. tools/exact_scan.py recasts the LiDAR's ranges exactly
from that map, and noise_m:=<m> adds a normal error to each. Laptop only, on
its own ROS_DOMAIN_ID; needs ros-jazzy-nav2-loopback-sim and
ros-jazzy-nav2-map-server."""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessIO
from launch.substitutions import (Command, EnvironmentVariable,
                                  LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

ON_THE_START_MARK = "{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}"


def generate_launch_description():
    share = FindPackageShare("robot_description")
    urdf = Command(["xacro ", PathJoinSubstitution([share, "urdf", "robot.urdf.xacro"])])
    map_path = LaunchConfiguration("map")
    sim_map_path = LaunchConfiguration("sim_map")
    map_lifecycle = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_map",
        parameters=[{"autostart": True, "node_names": ["map_server", "planning_map_server"]}])
    simulator = Node(
        package="nav2_loopback_sim", executable="loopback_simulator",
        parameters=[{"base_frame_id": "base_link", "scan_frame_id": "laser",
                     "publish_clock": False, "scan_range_max": 12.0}],
        remappings=[("odom", "ekf/odom"), ("scan", "sim_scan")])
    # Late enough that the simulator has found the LiDAR's frame: it stops
    # looking at its first pose, and without it publishes no scans. Once it
    # listens (-w 1): it may still be starting.
    initial_pose = TimerAction(period=3.0, actions=[ExecuteProcess(cmd=[
        "ros2", "topic", "pub", "-w", "1", "--times", "3", "--rate", "1", "/initialpose",
        "geometry_msgs/msg/PoseWithCovarianceStamped", ON_THE_START_MARK])])
    started = []

    # Once the map servers are active: the simulator asks for its map once, and
    # an inactive server sends back an empty one, which crashes its LiDAR.
    def start_simulator(event):
        if b"Managed nodes are active" in event.text and not started:
            started.append(True)
            return [simulator, initial_pose]
        return None

    return LaunchDescription([
        # The map image, without its .yaml extension, as localization.launch.py's.
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution(
            [EnvironmentVariable("HOME"), "maps", "room"])),
        DeclareLaunchArgument("sim_map", default_value=map_path),
        DeclareLaunchArgument("noise_m", default_value="0.0"),
        Node(package="robot_description", executable="exact_scan.py",
             arguments=[sim_map_path, LaunchConfiguration("noise_m")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}]),
        # The simulator asks this one, by name, for the map its LiDAR sees.
        Node(package="nav2_map_server", executable="map_server",
             parameters=[{"yaml_filename": [sim_map_path, ".yaml"]}],
             remappings=[("map", "sim_map")]),
        Node(package="nav2_map_server", executable="map_server",
             name="planning_map_server",
             parameters=[{"yaml_filename": [map_path, ".yaml"]}]),
        map_lifecycle,
        RegisterEventHandler(OnProcessIO(target_action=map_lifecycle,
                                         on_stdout=start_simulator, on_stderr=start_simulator)),
    ])
