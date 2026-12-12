"""ROS artifacts derived from canonical configuration (no ROS imports needed)."""
import math
import re
import xml.etree.ElementTree as ET


def joint_names(config):
    names = [m["name"] for m in config["modules"]]
    if any(re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name) is None for name in names):
        raise ValueError("ROS module names must start with a letter and contain only letters, digits or underscores")
    return [(name + "_steering_joint", name + "_drive_joint") for name in names]


def robot_description(config, native_backend=None):
    joints = joint_names(config)
    robot = ET.Element("robot", name="rone_swerve")
    base = ET.SubElement(robot, "link", name="base_link")
    visual = ET.SubElement(base, "visual")
    ET.SubElement(visual, "origin", xyz="0 0 0.1")
    geometry = ET.SubElement(visual, "geometry")
    width = 2 * max(abs(m["y_m"]) for m in config["modules"]) + 0.15
    length = 2 * max(abs(m["x_m"]) for m in config["modules"]) + 0.15
    ET.SubElement(geometry, "box", size=f"{length} {width} 0.15")
    for module, (steering_joint, drive_joint) in zip(config["modules"], joints):
        name = module["name"]
        ET.SubElement(robot, "link", name=name + "_steering_link")
        wheel = ET.SubElement(robot, "link", name=name + "_wheel_link")
        visual = ET.SubElement(wheel, "visual")
        ET.SubElement(visual, "origin", rpy=f"{math.pi/2} 0 0")
        geometry = ET.SubElement(visual, "geometry")
        ET.SubElement(geometry, "cylinder", radius=str(module["wheel_radius_m"]), length="0.06")
        joint = ET.SubElement(robot, "joint", name=steering_joint, type="revolute")
        ET.SubElement(joint, "parent", link="base_link")
        ET.SubElement(joint, "child", link=name + "_steering_link")
        ET.SubElement(joint, "origin", xyz=f"{module['x_m']} {module['y_m']} 0")
        ET.SubElement(joint, "axis", xyz="0 0 1")
        ET.SubElement(joint, "limit", lower=str(module["steering"]["min_angle_rad"]),
                      upper=str(module["steering"]["max_angle_rad"]), effort="0",
                      velocity=str(config["limits"]["max_steering_rate_rad_s"]))
        joint = ET.SubElement(robot, "joint", name=drive_joint, type="continuous")
        ET.SubElement(joint, "parent", link=name + "_steering_link")
        ET.SubElement(joint, "child", link=name + "_wheel_link")
        ET.SubElement(joint, "axis", xyz="0 1 0")
    if native_backend is not None:
        if native_backend not in ("mock", "socketcan"):
            raise ValueError("Native hardware supports mock/socketcan; use the gateway for other CAN interfaces")
        system = ET.SubElement(robot, "ros2_control", name="rone_system", type="system")
        hardware = ET.SubElement(system, "hardware")
        ET.SubElement(hardware, "plugin").text = "rone_hardware/SwerveSystem"
        for key, value in {"backend": native_backend, "channel": config["can"]["channel"], **config["limits"]}.items():
            ET.SubElement(hardware, "param", name=key).text = str(value)
        for module, (steering_joint, drive_joint) in zip(config["modules"], joints):
            steering = module["steering"]
            values = {"module_name": module["name"], "x_m": module["x_m"], "y_m": module["y_m"],
                      "wheel_radius_m": module["wheel_radius_m"], "drive_gear_ratio": module["drive_gear_ratio"],
                      "min_angle_rad": steering["min_angle_rad"], "max_angle_rad": steering["max_angle_rad"],
                      "zero_offset_rad": steering["zero_offset_rad"], "steering_direction": steering["direction"],
                      "drive_direction": module["drive"]["direction"], "steering_node_id": steering["node_id"],
                      "drive_node_id": module["drive"]["node_id"], "steering_configured": steering["configured"],
                      "drive_calibrated": module["drive"]["calibrated"],
                      "experimental_extended_range": steering["experimental_extended_range"]}
            values["drive_axis"] = module["drive"]["axis"]
            values["drive_watchdog_verified"] = module["drive"]["watchdog_verified"]
            joint = ET.SubElement(system, "joint", name=steering_joint)
            for key, value in values.items():
                ET.SubElement(joint, "param", name=key).text = str(value).lower() if isinstance(value, bool) else str(value)
            ET.SubElement(joint, "command_interface", name="position")
            for interface in ("position", "feedback_age", "sample_id", "reference_confirmed", "fault"):
                ET.SubElement(joint, "state_interface", name=interface)
            joint = ET.SubElement(system, "joint", name=drive_joint)
            ET.SubElement(joint, "command_interface", name="velocity")
            for interface in ("position", "velocity", "feedback_age", "sample_id", "fault"):
                ET.SubElement(joint, "state_interface", name=interface)
    ET.indent(robot)
    return ET.tostring(robot, encoding="unicode")


def controller_parameters(config):
    joint_names(config)
    modules = config["modules"]
    controller = {"module_names": [m["name"] for m in modules],
                  **{key: [float(m[key]) for m in modules] for key in ("x_m", "y_m", "wheel_radius_m")},
                  "steering_min_rad": [m["steering"]["min_angle_rad"] for m in modules],
                  "steering_max_rad": [m["steering"]["max_angle_rad"] for m in modules],
                  **config["limits"]}
    return {"controller_manager": {"ros__parameters": {
                "update_rate": 100, "hardware_components_initial_state": {"inactive": ["rone_system"]},
                "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"},
                "rone_controller": {"type": "rone_hardware/SwerveController"}}},
            "rone_controller": {"ros__parameters": controller},
            "joint_state_broadcaster": {"ros__parameters": {"use_local_topics": False}}}


def navigation_parameters(config, template):
    """Derive chassis geometry and limits, retaining user-owned navigation settings."""
    import copy
    result = copy.deepcopy(template)
    limit = config["limits"]
    speed, acceleration, yaw = limit["max_speed_mps"], limit["max_acceleration_mps2"], limit["max_yaw_rate_rad_s"]
    ctrl = result["controller_server"]["ros__parameters"]["FollowPath"]
    ctrl.update(vx_max=speed, vx_min=-speed, vy_max=speed, wz_max=yaw,
                ax_max=acceleration, ax_min=-acceleration, ay_max=acceleration, ay_min=-acceleration)
    smooth = result["velocity_smoother"]["ros__parameters"]
    smooth.update(max_velocity=[speed, speed, yaw], min_velocity=[-speed, -speed, -yaw],
                  max_accel=[acceleration, acceleration, 1.0], max_decel=[-acceleration, -acceleration, -1.0],
                  velocity_timeout=limit["command_timeout_s"])
    # Conservative rectangular reference footprint around wheels; actual robot
    # overhangs must be supplied by the integrator before navigation use.
    x = max(abs(m["x_m"]) + m["wheel_radius_m"] for m in config["modules"])
    y = max(abs(m["y_m"]) + m["wheel_radius_m"] for m in config["modules"])
    footprint = str([[x, y], [x, -y], [-x, -y], [-x, y]])
    for name in ("local_costmap", "global_costmap"):
        result[name][name]["ros__parameters"]["footprint"] = footprint
    return result
