import math
import unittest

from rone_ros2.odometry import WheelOdometry


MODULES = [dict(name=name, x_m=x, y_m=y, wheel_radius_m=0.2)
           for name, x, y in (("fl", .4, .3), ("fr", .4, -.3), ("rl", -.4, .3), ("rr", -.4, -.3))]


def feed(estimator, t, vx=0.0, vy=0.0, wz=0.0, elapsed=None, stagger=0.0):
    if elapsed is None:
        elapsed = t
    for i, module in enumerate(MODULES):
        wheel_x, wheel_y = vx - wz * module["y_m"], vy + wz * module["x_m"]
        speed = math.hypot(wheel_x, wheel_y)
        angle = math.atan2(wheel_y, wheel_x)
        stamp = t + i * stagger
        estimator.push(module["name"] + "_steering_joint", stamp, angle)
        estimator.push(module["name"] + "_drive_joint", stamp, (elapsed + i * stagger) * speed / .2, speed / .2)


class OdometryTests(unittest.TestCase):
    def estimate(self, vx, vy, wz):
        estimator = WheelOdometry(MODULES)
        feed(estimator, 0, vx, vy, wz)
        self.assertIsNone(estimator.update(0))
        feed(estimator, .1, vx, vy, wz)
        return estimator.update(.1)

    def test_forward_measured_distance(self):
        result = self.estimate(1, 0, 0)
        self.assertAlmostEqual(result.x, .1)
        self.assertAlmostEqual(result.y, 0)
        self.assertAlmostEqual(result.vx, 1)

    def test_sideways_measured_steering(self):
        # No commands are supplied; pi/2 encoder angles determine motion.
        result = self.estimate(0, 1, 0)
        self.assertAlmostEqual(result.x, 0)
        self.assertAlmostEqual(result.y, .1)
        self.assertAlmostEqual(result.vy, 1)

    def test_pure_rotation(self):
        result = self.estimate(0, 0, 1)
        self.assertAlmostEqual(result.x, 0)
        self.assertAlmostEqual(result.y, 0)
        self.assertAlmostEqual(result.yaw, .1)
        self.assertAlmostEqual(result.wz, 1)

    def test_combined_motion_uses_se2(self):
        result = self.estimate(1, .2, 1)
        self.assertAlmostEqual(result.x, math.sin(.1) - .2 * (1 - math.cos(.1)))
        self.assertAlmostEqual(result.y, 1 - math.cos(.1) + .2 * math.sin(.1))

    def test_stationary_encoder_feedback_means_no_motion(self):
        result = self.estimate(0, 0, 0)
        self.assertEqual((result.x, result.y, result.yaw), (0, 0, 0))

    def test_asynchronous_samples_align_to_common_time(self):
        estimator = WheelOdometry(MODULES)
        feed(estimator, 0, vx=1, stagger=.001)
        feed(estimator, .1, vx=1, stagger=.001)
        self.assertIsNone(estimator.update(.103))
        feed(estimator, .2, vx=1, stagger=.001)
        result = estimator.update(.203)
        self.assertAlmostEqual(result.stamp, .2)
        self.assertAlmostEqual(result.x, .1)
        self.assertAlmostEqual(result.wz, 0)

    def test_stale_feedback_holds_pose_and_rebaselines(self):
        estimator = WheelOdometry(MODULES)
        feed(estimator, 0, vx=1)
        estimator.update(0)
        feed(estimator, .1, vx=1)
        estimator.update(.1)
        self.assertIsNone(estimator.update(1))
        self.assertEqual(estimator.status, "stale_feedback")
        feed(estimator, 1, vx=1)
        self.assertIsNone(estimator.update(1))
        self.assertAlmostEqual(estimator.x, .1)
        feed(estimator, 1.1, vx=1)
        self.assertAlmostEqual(estimator.update(1.1).x, .2)

    def test_encoder_reset_does_not_jump_pose(self):
        estimator = WheelOdometry(MODULES)
        feed(estimator, 0, vx=1, elapsed=100)
        estimator.update(0)
        feed(estimator, .1, vx=1, elapsed=0)
        self.assertIsNone(estimator.update(.1))
        self.assertEqual(estimator.status, "encoder_discontinuity")
        self.assertEqual(estimator.x, 0)
        feed(estimator, .2, vx=1, elapsed=.1)
        self.assertAlmostEqual(estimator.update(.2).x, .1)

    def test_clock_reset_clears_history_not_pose(self):
        estimator = WheelOdometry(MODULES)
        feed(estimator, 10, vx=1)
        estimator.update(10)
        feed(estimator, 10.1, vx=1)
        estimator.update(10.1)
        self.assertIsNone(estimator.update(1))
        self.assertEqual(estimator.status, "time_reset")
        self.assertAlmostEqual(estimator.x, .1)

    def test_invalid_sample_and_duplicate(self):
        estimator = WheelOdometry(MODULES)
        self.assertTrue(estimator.push("fl_drive_joint", 1, 0))
        self.assertFalse(estimator.push("fl_drive_joint", 1, 1))
        self.assertFalse(estimator.push("fl_drive_joint", 2, float("nan")))
        self.assertEqual(estimator.status, "invalid_feedback")

    def test_geometry_degeneracy_rejected(self):
        with self.assertRaises(ValueError):
            WheelOdometry([MODULES[0], MODULES[0]])


if __name__ == "__main__":
    unittest.main()
