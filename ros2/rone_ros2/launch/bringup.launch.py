"""One launch, exactly one CAN owner and exactly one odometry TF publisher."""
from pathlib import Path
import json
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
    from rone_ros2.generation import robot_description, controller_parameters
    path = LaunchConfiguration("config").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    config = Config.load(path).to_dict()
    common = {"config_file": path, "use_sim_time": sim_time}
    nodes = []
    if mode == "gateway":
        description = robot_description(config)
        nodes.append(Node(package="rone_ros2", executable="gateway", name="rone_gateway", output="screen",
                          parameters=[common, {"command_type": LaunchConfiguration("command_type").perform(context)}]))
    elif mode == "native":
        backend = "mock" if config["can"]["backend"] == "simulator" else config["can"]["backend"]
        description = robot_description(config, backend)
        descriptor, params_path = tempfile.mkstemp(prefix="rone-controllers-", suffix=".yaml")
        with os.fdopen(descriptor, "w") as stream:
            yaml.safe_dump(controller_parameters(config), stream)
        def cleanup(_context):
            Path(params_path).unlink(missing_ok=True)
            return []
        nodes += [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
                  Node(package="controller_manager", executable="ros2_control_node", output="screen",
                       parameters=[params_path, {"use_sim_time": sim_time}],
                       remappings=[("~/robot_description", "/robot_description")]),
                  Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"], output="screen"),
                  Node(package="controller_manager", executable="spawner", arguments=["rone_controller", "--inactive", "--param-file", params_path], output="screen"),
                  Node(package="rone_ros2", executable="feedback_bridge", parameters=[{"use_sim_time": sim_time}])]
    else:
        raise ValueError("mode must be gateway or native")
    nodes += [Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
                   parameters=[{"robot_description": description, "use_sim_time": sim_time}])]
    if len(config["modules"]) >= 2:
        nodes.append(Node(package="rone_ros2", executable="odometry", name="rone_odometry", output="screen", parameters=[common]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory("rone_ros2")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(Path(share) / "config" / "vehicle.json")),
        DeclareLaunchArgument("mode", default_value="gateway", description="gateway: SDK adapters; native: ros2_control SocketCAN/mock"),
        DeclareLaunchArgument("command_type", default_value="TwistStamped", description="Gateway only: Twist or TwistStamped"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_launch)])
