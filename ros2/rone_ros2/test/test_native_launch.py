"""Jazzy CI integration: plugin loading, mock hardware, controller and odometry."""
import time
import unittest
try:
    import launch
    import launch_testing
    import launch_testing.actions
    import pytest
    import rclpy
    from rclpy.task import Future
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from controller_manager_msgs.srv import ListControllers, SetHardwareComponentState, SwitchController
except ImportError as error:
    raise unittest.SkipTest("ROS Jazzy integration dependencies are unavailable") from error


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rone_ros2")
    return launch.LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(share + "/launch/bringup.launch.py"),
                                 launch_arguments={"mode": "native"}.items()),
        launch_testing.actions.ReadyToTest()])


class NativeIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("rone_native_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_plugins_and_feedback_pipeline(self):
        odometry = []
        subscription = self.node.create_subscription(Odometry, "odom", odometry.append, 10)
        hardware = self.node.create_client(SetHardwareComponentState, "/controller_manager/set_hardware_component_state")
        self.assertTrue(hardware.wait_for_service(timeout_sec=30))
        deadline = time.monotonic() + 15
        while not odometry and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.assertTrue(odometry, "Inactive mock hardware must publish measured feedback")
        # The broadcaster can produce odometry before the separate chassis
        # spawner has finished loading/configuring its controller. Observe the
        # controller manager's actual state rather than treating feedback as a
        # readiness signal for another independently launched process.
        listing = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self.assertTrue(listing.wait_for_service(timeout_sec=10))
        controller_ready = Future()
        pending = None
        observed = {}

        def record_state(response_future):
            nonlocal observed
            response = response_future.result()
            observed = {entry.name: entry.state for entry in response.controller}
            if observed.get("rone_controller") == "inactive" and not controller_ready.done():
                controller_ready.set_result(True)

        def query_state():
            nonlocal pending
            if not controller_ready.done() and (pending is None or pending.done()):
                pending = listing.call_async(ListControllers.Request())
                pending.add_done_callback(record_state)

        timer = self.node.create_timer(0.1, query_state)
        try:
            query_state()
            rclpy.spin_until_future_complete(self.node, controller_ready, timeout_sec=30)
        finally:
            timer.cancel()
            self.node.destroy_timer(timer)
            self.node.destroy_client(listing)
        self.assertTrue(controller_ready.done(), f"Chassis controller never reached inactive state: {observed}")
        request = SetHardwareComponentState.Request()
        request.name, request.target_state.id = "rone_system", 3
        future = hardware.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done())
        self.assertTrue(future.result().ok)
        switch = self.node.create_client(SwitchController, "/controller_manager/switch_controller")
        self.assertTrue(switch.wait_for_service(timeout_sec=10))
        request = SwitchController.Request()
        request.activate_controllers = ["rone_controller"]
        request.strictness = 2
        request.timeout.sec = 10
        future = switch.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=15)
        self.assertTrue(future.done())
        self.assertTrue(future.result().ok)
        command = self.node.create_publisher(TwistStamped, "cmd_vel", 1)
        origin = odometry[-1].pose.pose.position.y
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            message = TwistStamped()
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.header.frame_id = "base_link"
            message.twist.linear.y = .15
            command.publish(message)
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.assertGreater(odometry[-1].pose.pose.position.y - origin, .02)
        self.node.destroy_subscription(subscription)
