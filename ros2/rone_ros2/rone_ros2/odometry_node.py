"""Separate ROS wheel odometry component. It is the only odom TF publisher."""
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from tf2_ros import TransformBroadcaster

from .odometry import WheelOdometry


class OdometryNode(Node):
    def __init__(self):
        super().__init__("rone_odometry")
        from rone_swerve import Config
        self.declare_parameter("config_file", "")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("position_variance", 0.02)
        self.declare_parameter("yaw_variance", 0.04)
        self.declare_parameter("velocity_variance", 0.04)
        self.declare_parameter("yaw_rate_variance", 0.08)
        config = Config.load(self.get_parameter("config_file").value).to_dict()
        limits = config["limits"]
        self.estimator = WheelOdometry(config["modules"], limits["feedback_timeout_s"],
                                       limits["max_speed_mps"], limits["max_steering_rate_rad_s"])
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.tf = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None
        self.publisher = self.create_publisher(Odometry, "odom", 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.create_subscription(JointState, "rone/feedback", self.feedback, 100)
        self.create_timer(0.02, self.update)
        self.last_status = None

    def feedback(self, message):
        if len(message.name) != len(message.position):
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        for i, name in enumerate(message.name):
            velocity = message.velocity[i] if len(message.velocity) == len(message.name) else 0.0
            self.estimator.push(name, stamp, message.position[i], velocity)

    def update(self):
        now = self.get_clock().now()
        estimate = self.estimator.update(now.nanoseconds / 1e9)
        if self.last_status != self.estimator.status:
            self.last_status = self.estimator.status
            status = DiagnosticStatus()
            status.name, status.hardware_id = "rone/odometry", "wheel_encoders"
            status.level = DiagnosticStatus.OK if self.last_status == "ok" else DiagnosticStatus.WARN
            status.message = self.last_status
            diagnostic = DiagnosticArray()
            diagnostic.header.stamp = now.to_msg()
            diagnostic.status = [status]
            self.diagnostics.publish(diagnostic)
        if estimate is None:
            return
        message = Odometry()
        message.header.stamp = Time(nanoseconds=int(estimate.stamp * 1e9)).to_msg()
        message.header.frame_id, message.child_frame_id = self.odom_frame, self.base_frame
        message.pose.pose.position.x, message.pose.pose.position.y = estimate.x, estimate.y
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(estimate.yaw / 2.0), math.cos(estimate.yaw / 2.0)
        message.twist.twist.linear.x, message.twist.twist.linear.y = estimate.vx, estimate.vy
        message.twist.twist.angular.z = estimate.wz
        for axis in (2, 3, 4):
            message.pose.covariance[axis * 6 + axis] = 1e6
            message.twist.covariance[axis * 6 + axis] = 1e6
        for axis in (0, 1):
            message.pose.covariance[axis * 6 + axis] = self.get_parameter("position_variance").value
            message.twist.covariance[axis * 6 + axis] = self.get_parameter("velocity_variance").value
        message.pose.covariance[35] = self.get_parameter("yaw_variance").value
        message.twist.covariance[35] = self.get_parameter("yaw_rate_variance").value
        self.publisher.publish(message)
        if self.tf is not None:
            transform = TransformStamped()
            transform.header, transform.child_frame_id = message.header, self.base_frame
            transform.transform.translation.x, transform.transform.translation.y = estimate.x, estimate.y
            transform.transform.rotation = message.pose.pose.orientation
            self.tf.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OdometryNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
