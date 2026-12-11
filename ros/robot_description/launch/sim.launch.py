"""The robot in Nav2's loopback simulator, on the laptop: it drives by /cmd_vel
on a saved map and sees the map's walls, starting on the map's origin, the
start mark, which scripts/start_pose.py sends it. It publishes
map -> odom -> base_link in place of localization and the EKF, so
nav2.launch.py and our planner run on it as on the robot.
sim_map:=<path> gives the simulator's LiDAR a different map, such as one with a
box drawn in by tools/add_box.py, while the planners keep map's on /map; RViz
can show it on /sim_map. tools/simulated_lidar.py recasts the LiDAR's ranges
exactly from that map, and noise_m:=<m> adds a normal error to each; RViz's
Publish Point drops a box where it's clicked. explore:=true leaves /map and
map -> odom to SLAM Toolbox, mapping from nothing as on the robot, for
robot_nav.launch.py explore:=true; sim_map is then the world, closed all round
(tools/solid_world.py).
Laptop only, on its own ROS_DOMAIN_ID; needs ros-jazzy-nav2-loopback-sim and
ros-jazzy-nav2-map-server."""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, EnvironmentVariable,
                                  LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    share = FindPackageShare("robot_description")
    urdf = Command(["xacro ", PathJoinSubstitution([share, "urdf", "robot.urdf.xacro"])])
    map_path = LaunchConfiguration("map")
    sim_map_path = LaunchConfiguration("sim_map")
    explore = LaunchConfiguration("explore").perform(context).lower() == "true"
    map_servers = ["map_server"] if explore else ["map_server", "planning_map_server"]
    map_lifecycle = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_map",
        parameters=[{"autostart": True, "node_names": map_servers}])
    simulator = Node(
        package="nav2_loopback_sim", executable="loopback_simulator",
        parameters=[{"base_frame_id": "base_link", "scan_frame_id": "laser",
                     "publish_clock": False, "scan_range_max": 12.0,
                     "publish_map_odom_tf": not explore}],
        remappings=[("odom", "ekf/odom"), ("scan", "sim_scan")])
    # SLAM Toolbox's launch configures it, then activates it once configured;
    # started with everything else, the reply to configure can be lost, and
    # it's never activated.
    mapping = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([share, "launch", "slam.launch.py"])))
    started = []

    # Once the map servers are active: the simulator asks for its map once, and
    # an inactive server sends back an empty one, which crashes its LiDAR.
    def start_simulator(event):
        if b"Managed nodes are active" in event.text and not started:
            started.append(True)
            return [simulator, mapping] if explore else [simulator]
        return None

    actions = [
        # With SLAM mapping, map is where the simulator started: odom.
        Node(package="robot_description", executable="simulated_lidar.py",
             arguments=[sim_map_path, LaunchConfiguration("noise_m"),
                        "odom" if explore else "map"]),
        Node(package="robot_description", executable="start_pose.py"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}]),
        # The simulator asks this one, by name, for the map its LiDAR sees.
        Node(package="nav2_map_server", executable="map_server",
             parameters=[{"yaml_filename": [sim_map_path, ".yaml"]}],
             remappings=[("map", "sim_map")]),
        map_lifecycle,
        RegisterEventHandler(OnProcessIO(target_action=map_lifecycle,
                                         on_stdout=start_simulator, on_stderr=start_simulator)),
    ]
    if not explore:
        actions.append(Node(package="nav2_map_server", executable="map_server",
                            name="planning_map_server",
                            parameters=[{"yaml_filename": [map_path, ".yaml"]}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # The map image, without its .yaml extension, as localization.launch.py's.
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution(
            [EnvironmentVariable("HOME"), "maps", "room"])),
        DeclareLaunchArgument("sim_map", default_value=LaunchConfiguration("map")),
        DeclareLaunchArgument("noise_m", default_value="0.0"),
        DeclareLaunchArgument("explore", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])
