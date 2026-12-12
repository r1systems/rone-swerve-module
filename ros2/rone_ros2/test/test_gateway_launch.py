"""Jazzy CI integration: native SDK -> simulated CAN -> ROS feedback/odom/TF."""
import time
import unittest
try:
    import launch
    import launch_testing
    import launch_testing.actions
    import pytest
    import rclpy
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
except ImportError as error:
    raise unittest.SkipTest("ROS Jazzy integration dependencies are unavailable") from error


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rone_ros2")
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(share + "/launch/bringup.launch.py"),
                                 launch_arguments={"mode": "gateway"}.items()),
        launch_testing.actions.ReadyToTest()])


class GatewayIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("rone_gateway_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_simulated_measured_motion_and_stop(self):
        odometry, joints, transforms = [], [], []
        subscriptions = [self.node.create_subscription(Odometry, "odom", odometry.append, 10),
                         self.node.create_subscription(JointState, "rone/feedback", joints.append, 100),
                         self.node.create_subscription(TFMessage, "tf", transforms.append, 100)]
        start = self.node.create_client(Trigger, "rone/start")
        self.assertTrue(start.wait_for_service(timeout_sec=30))
        deadline = time.monotonic() + 10
        while not odometry and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.assertTrue(odometry, "No measured odometry before activation")
        origin = odometry[-1].pose.pose.position.x
        future = start.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success, future.result().message)
        command = self.node.create_publisher(TwistStamped, "cmd_vel", 1)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            message = TwistStamped()
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.header.frame_id = "base_link"
            message.twist.linear.x = .2
            command.publish(message)
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.assertGreater(odometry[-1].pose.pose.position.x - origin, .02)
        self.assertTrue(any(m.name[0].endswith("_drive_joint") and m.velocity for m in joints))
        self.assertTrue(any(t.header.frame_id == "odom" and t.child_frame_id == "base_link"
                            for message in transforms for t in message.transforms))
        # Missing commands must stop motion through the same SDK timeout path.
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.assertLess(abs(odometry[-1].twist.twist.linear.x), .02)
        for subscription in subscriptions:
            self.node.destroy_subscription(subscription)
