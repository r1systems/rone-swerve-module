"""Optional Nav2 servers. Customer supplies map, map->odom and perception."""
from pathlib import Path
import math
import os
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    from rone_swerve import Config
    from rone_ros2.generation import navigation_parameters
    config = Config.load(LaunchConfiguration("config").perform(context)).to_dict()
    with open(LaunchConfiguration("params_file").perform(context), encoding="utf-8") as stream:
        parameters = navigation_parameters(config, yaml.safe_load(stream))
    footprint_text = LaunchConfiguration("footprint").perform(context)
    if footprint_text:
        footprint = yaml.safe_load(footprint_text)
        if (not isinstance(footprint, list) or len(footprint) < 3 or
                any(not isinstance(point, list) or len(point) != 2 or
                    any(not isinstance(value, (int, float)) or not math.isfinite(value) for value in point)
                    for point in footprint)):
            raise ValueError("footprint must be a YAML polygon of at least three finite [x,y] points")
        for name in ("local_costmap", "global_costmap"):
            parameters[name][name]["ros__parameters"]["footprint"] = str(footprint)
    sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    for node in parameters.values():
        if "ros__parameters" in node:
            node["ros__parameters"]["use_sim_time"] = sim_time
    for name in ("local_costmap", "global_costmap"):
        parameters[name][name]["ros__parameters"]["use_sim_time"] = sim_time
    descriptor, filename = tempfile.mkstemp(prefix="rone-nav2-", suffix=".yaml")
    with os.fdopen(descriptor, "w") as stream:
        yaml.safe_dump(parameters, stream)
    servers = [("nav2_controller", "controller_server"), ("nav2_planner", "planner_server"),
               ("nav2_smoother", "smoother_server"), ("nav2_behaviors", "behavior_server"),
               ("nav2_bt_navigator", "bt_navigator"), ("nav2_velocity_smoother", "velocity_smoother")]
    nodes = []
    for package, name in servers:
        remaps = [("cmd_vel", "cmd_vel_nav")] if name in ("controller_server", "behavior_server", "velocity_smoother") else []
        if name == "velocity_smoother":
            remaps.append(("cmd_vel_smoothed", "cmd_vel"))
        nodes.append(Node(package=package, executable=name, name=name, output="screen", parameters=[filename], remappings=remaps))
    nodes.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
                      parameters=[{"use_sim_time": sim_time, "autostart": True, "node_names": [name for _, name in servers]}]))
    def cleanup(_context):
        Path(filename).unlink(missing_ok=True)
        return []
    nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("rone_ros2"))
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config" / "vehicle.json")),
        DeclareLaunchArgument("params_file", default_value=str(share / "config" / "nav2.yaml")),
        DeclareLaunchArgument("footprint", default_value="", description="Actual chassis polygon [[x,y],...]; empty uses wheel envelope"),
        DeclareLaunchArgument("use_sim_time", default_value="false"), OpaqueFunction(function=_launch)])
