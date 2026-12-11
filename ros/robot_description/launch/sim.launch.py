"""The robot in Nav2's loopback simulator, on the laptop and its own
ROS_DOMAIN_ID. Needs ros-jazzy-nav2-loopback-sim and ros-jazzy-nav2-map-server.
sim_map:=<path> gives the simulator's LiDAR a different map (tools/add_box.py),
and noise_m:=<m> an error on each range. explore:=true maps from nothing with
SLAM Toolbox, with sim_map as the world (tools/solid_world.py)."""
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
    # Started later, or the reply that activates SLAM Toolbox can be lost.
    mapping = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([share, "launch", "slam.launch.py"])))
    started = []

    # Once the map servers are active: an inactive one sends back an empty map,
    # which crashes the simulator's LiDAR.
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
