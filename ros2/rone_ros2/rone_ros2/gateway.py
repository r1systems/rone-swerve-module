"""Exclusive ROS bus owner using the installed RONE Python SDK."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist, TwistStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_srvs.srv import Trigger
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import SetParametersResult


class Gateway(Node):
    def __init__(self):
        super().__init__("rone_gateway")
        from rone_swerve import Config, SwerveSystem
        self.declare_parameter("config_file", "")
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("command_type", "TwistStamped")
        self.declare_parameter("base_frame", "base_link")
        path = self.get_parameter("config_file").value
        if not path:
            raise ValueError("config_file is required")
        config = Config.load(path)
        self.system = SwerveSystem(config)
        self.system.connect()
        self.config = config.to_dict()
        self.frame = self.get_parameter("base_frame").value
        self.last_receipts = {}
        self.last_ros_time = None
        self.last_diagnostics = 0.0
        self.feedback_pub = self.create_publisher(JointState, "rone/feedback", 100)
        self.joints_pub = self.create_publisher(JointState, "joint_states", 10)
        self.diagnostic_pub = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        command_type = self.get_parameter("command_type").value
        if command_type == "TwistStamped":
            self.create_subscription(TwistStamped, "cmd_vel", self.stamped_command, 1)
        elif command_type == "Twist":
            self.create_subscription(Twist, "cmd_vel", self.command, 1)
        else:
            raise ValueError("command_type must be Twist or TwistStamped")
        self.create_service(Trigger, "rone/start", self.start)
        self.create_service(Trigger, "rone/stop", self.stop)
        self.create_service(SetParameters, "rone/confirm_reference", self.confirm_reference)
        rate = float(self.get_parameter("rate_hz").value)
        if not math.isfinite(rate) or not 1.0 <= rate <= 1000.0:
            raise ValueError("rate_hz must be in [1, 1000]")
        self.create_timer(1.0 / rate, self.update)
        self.get_logger().info("Connected; call rone/start after commissioning. No motion on connect.")

    def stamped_command(self, message):
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        age = now - stamp
        if message.header.frame_id not in ("", self.frame):
            self.get_logger().warning("Rejected command with non-body frame", throttle_duration_sec=2.0)
            return
        if age < -0.05 or age > self.config["limits"]["command_timeout_s"]:
            self.get_logger().warning("Rejected expired/future velocity command", throttle_duration_sec=2.0)
            return
        self.command(message.twist)

    def command(self, message):
        try:
            self.system.command(message.linear.x, message.linear.y, message.angular.z)
        except (ValueError, RuntimeError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)

    def start(self, request, response):
        del request
        try:
            self.system.start()
            response.success, response.message = True, "Startup requested; readiness is reported in diagnostics"
        except (ValueError, RuntimeError) as error:
            response.success, response.message = False, str(error)
        return response

    def stop(self, request, response):
        del request
        self.system.stop()
        response.success, response.message = True, "Stopped"
        return response

    def confirm_reference(self, request, response):
        for parameter in request.parameters:
            result = SetParametersResult()
            try:
                if parameter.value.type != 3:
                    raise ValueError("Reference must be a double physical angle in radians")
                self.system.confirm_reference(parameter.name, parameter.value.double_value)
                result.successful, result.reason = True, "Session reference confirmed"
            except (ValueError, RuntimeError) as error:
                result.successful, result.reason = False, str(error)
            response.results.append(result)
        return response

    def update(self):
        mono = time.monotonic()
        now = self.get_clock().now()
        if self.last_ros_time is not None and now.nanoseconds < self.last_ros_time:
            self.last_receipts.clear()
            self.system.stop()
        self.last_ros_time = now.nanoseconds
        try:
            self.system.tick()
            snapshot = self.system.snapshot()
        except (ValueError, RuntimeError, OSError) as error:
            self.system.stop()
            self.get_logger().error(str(error), throttle_duration_sec=2.0)
            return
        mono = time.monotonic()
        now = self.get_clock().now()
        aggregate = JointState()
        aggregate.header.stamp = now.to_msg()
        aggregate.header.frame_id = self.frame
        for module in snapshot["modules"]:
            if module.get("fault"):
                continue
            for kind in ("steering", "drive"):
                name = f"{module['name']}_{kind}_joint"
                receipt = module[f"{kind}_received_at"]
                position = module["steering_angle_rad"] if kind == "steering" else module["drive_position_rad"]
                velocity = 0.0 if kind == "steering" else module["drive_velocity_rad_s"]
                if kind == "drive" and any(module[key] is None or
                        mono - module[key] > self.config["limits"]["feedback_timeout_s"]
                        for key in ("speed_received_at", "status_received_at")):
                    continue
                if receipt is None or position is None or velocity is None or receipt <= 0:
                    continue
                if not all(math.isfinite(v) for v in (receipt, position, velocity)):
                    continue
                if mono - receipt > self.config["limits"]["feedback_timeout_s"]:
                    continue
                aggregate.name.append(name)
                aggregate.position.append(position)
                # Steering velocity is unavailable in the SDK snapshot: omit the
                # aggregate velocity array instead of claiming a measured zero.
                if self.last_receipts.get(name) == receipt:
                    continue
                self.last_receipts[name] = receipt
                message = JointState()
                message.header.stamp = Time(nanoseconds=max(0, now.nanoseconds - int(max(0.0, mono - receipt) * 1e9))).to_msg()
                message.header.frame_id = self.frame
                message.name, message.position = [name], [position]
                message.velocity = [velocity] if kind == "drive" else []
                self.feedback_pub.publish(message)
        if aggregate.name:
            self.joints_pub.publish(aggregate)
        if mono - self.last_diagnostics > 0.5:
            self.last_diagnostics = mono
            diagnostic = DiagnosticArray()
            diagnostic.header.stamp = now.to_msg()
            for module in snapshot["modules"]:
                status = DiagnosticStatus()
                status.name = "rone/" + module["name"]
                status.hardware_id = module["name"]
                status.level = DiagnosticStatus.ERROR if module.get("fault") else (DiagnosticStatus.OK if module.get("ready") else DiagnosticStatus.WARN)
                status.message = str(module.get("fault") or ("ready" if module.get("ready") else "not ready"))
                status.values = [KeyValue(key=key, value=str(value)) for key, value in module.items()]
                diagnostic.status.append(status)
            self.diagnostic_pub.publish(diagnostic)

    def destroy_node(self):
        if hasattr(self, "system"):
            self.system.stop()
            self.system.disconnect()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Gateway()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
