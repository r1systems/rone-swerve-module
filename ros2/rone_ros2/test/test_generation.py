import unittest
import xml.etree.ElementTree as ET
from rone_swerve import Config
from rone_ros2.generation import controller_parameters, robot_description


class GenerationTests(unittest.TestCase):
    def test_one_geometry_source_for_native_and_visuals(self):
        config = Config.default_vehicle().to_dict()
        config["modules"][0]["x_m"] = .731
        config["modules"][0]["steering"]["zero_offset_rad"] = .3
        robot = ET.fromstring(robot_description(config, "mock"))
        module = config["modules"][0]
        joint = robot.find(f"joint[@name='{module['name']}_steering_joint']")
        self.assertAlmostEqual(float(joint.find("origin").get("xyz").split()[0]), .731)
        params = controller_parameters(config)["rone_controller"]["ros__parameters"]
        self.assertEqual(params["x_m"][0], .731)
        # Physical joint geometry never applies the motor offset a second time.
        self.assertIsNone(joint.find("origin").get("rpy"))
        system = robot.find("ros2_control")
        self.assertEqual(system.find("hardware/plugin").text, "rone_hardware/SwerveSystem")
        self.assertEqual(len(system.findall("joint")), 2 * len(config["modules"]))

    def test_gateway_urdf_has_no_native_bus_owner(self):
        robot = ET.fromstring(robot_description(Config.default_vehicle().to_dict()))
        self.assertIsNone(robot.find("ros2_control"))

    def test_export_never_persists_reference_confirmation(self):
        config = Config.default_vehicle().to_dict()
        config["modules"][0]["steering"]["reference_confirmed"] = True
        text = robot_description(config, "mock")
        self.assertNotIn('<param name="reference_confirmed">', text)

    def test_non_ros_joint_names_rejected(self):
        config = Config.default_vehicle().to_dict()
        config["modules"][0]["name"] = "front left"
        with self.assertRaises(ValueError):
            robot_description(config)

    def test_r1_driver_motor_and_timeout_are_exported(self):
        config = Config.default_module().to_dict()
        config["modules"][0]["drive"]["axis"] = 2
        joint = ET.fromstring(robot_description(config, "socketcan")).find("ros2_control/joint")
        self.assertEqual(joint.find("param[@name='drive_axis']").text, "2")
        self.assertEqual(joint.find("param[@name='drive_watchdog_verified']").text, "false")
