"""Preserve per-axis sample age from ros2_control's dynamic state broadcaster."""
import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from control_msgs.msg import DynamicJointState
from sensor_msgs.msg import JointState


class FeedbackBridge(Node):
    def __init__(self):
        super().__init__("rone_feedback_bridge")
        self.last_samples = {}
        self.publisher = self.create_publisher(JointState, "rone/feedback", 100)
        self.create_subscription(DynamicJointState, "dynamic_joint_states", self.feedback, 100)

    def feedback(self, message):
        sample_clock_ns = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        for name, interfaces in zip(message.joint_names, message.interface_values):
            values = dict(zip(interfaces.interface_names, interfaces.values))
            if values.get("fault", 0.0) != 0.0:
                continue
            if "feedback_age" not in values or "sample_id" not in values or "position" not in values:
                continue
            age, sample_id = values["feedback_age"], values["sample_id"]
            if not math.isfinite(age) or age < 0 or self.last_samples.get(name) == sample_id:
                continue
            self.last_samples[name] = sample_id
            sample = JointState()
            sample.header.stamp = Time(nanoseconds=max(0, sample_clock_ns - int(age * 1e9))).to_msg()
            sample.name, sample.position = [name], [values["position"]]
            sample.velocity = [values["velocity"]] if "velocity" in values else []
            self.publisher.publish(sample)


def main(args=None):
    rclpy.init(args=args)
    node = FeedbackBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
