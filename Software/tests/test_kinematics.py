"""Offline geometry and calibration checks; no hardware access."""
import math
import random
import unittest

from lamp_kinematics import Arm, IKError


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()

    def test_home_matches_drawing_and_raw_readings(self):
        pose = self.arm.forward(self.arm.home_angles)
        for actual, expected in zip(pose["position_mm"], (0, 0, 429.12)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(self.arm.angles_to_raw(self.arm.home_angles), self.arm.home)
        self.assertEqual(self.arm.raw_to_angles(self.arm.home), self.arm.home_angles)
        self.assertAlmostEqual(pose["direction"][2], 1)
        self.assertEqual(len(self.arm.inverse((0, 0, 429.12), 90)), 1)

    def test_independent_forward_geometry(self):
        # All links remain straight, elevated 30 degrees, base yawed 20 degrees.
        pose = self.arm.forward(self.arm.public_angles((20, 30, 0, 0)))
        radius = 329.12 * math.cos(math.radians(30))
        expected = (radius * math.cos(math.radians(20)),
                    radius * math.sin(math.radians(20)), 100 + 329.12 * 0.5)
        self.assertLess(math.dist(pose["position_mm"], expected), 1e-9)

    def test_calibrated_encoder_directions(self):
        raw = tuple(r+100 for r in self.arm.home)
        q = self.arm.raw_to_angles(raw)
        self.assertLess(q[0], 0)
        self.assertLess(q[1], self.arm.home_angles[1])
        self.assertLess(q[2], 0)
        self.assertGreater(q[3], 0)
        self.assertAlmostEqual(q[1]-self.arm.home_angles[1], q[2])
        self.assertEqual(self.arm.angles_to_raw(q), raw)

    def test_raw_and_continuous_limits_reject_instead_of_clip(self):
        for i in range(4):
            for value in (self.arm.low[i] - 1, self.arm.high[i] + 1):
                raw = list(self.arm.home)
                raw[i] = value
                with self.assertRaises(ValueError):
                    self.arm.raw_to_angles(raw)
            q = list(self.arm.continuous_to_angles(self.arm.low))
            q[i] -= self.arm.signs[i] * 0.001
            with self.assertRaises(ValueError):
                self.arm.angles_to_raw(q)

    def test_fk_ik_round_trip_across_workspace(self):
        rng = random.Random(445)
        checked = 0
        for _ in range(250):
            raw = tuple(rng.randint(lo, hi) % 4096 for lo, hi in zip(self.arm.low, self.arm.high))
            q = self.arm.raw_to_angles(raw)
            pose = self.arm.forward(q)
            solutions = self.arm.inverse(pose["position_mm"], pose["pitch_deg"], seed=q)
            best = solutions[0]
            self.assertEqual(best["raw_preview"], raw)
            self.assertLess(best["position_error_mm"], 1e-5)
            checked += 1
        self.assertEqual(checked, 250)

    def test_unreachable_and_joint_limited_targets(self):
        with self.assertRaises(IKError):
            self.arm.inverse((500, 0, 100), 0)
        with self.assertRaises(IKError):
            self.arm.inverse((-329.12, 0, 100), 0)
        # No arbitrary endpoint clamping near full extension.
        with self.assertRaises(IKError):
            self.arm.inverse((329.121, 0, 100), 0)

    def test_table_beam_intersects_requested_point(self):
        result = self.arm.table_inverse((360, 0), 45, 100)
        solution = result["solutions"][0]
        pose = self.arm.forward(solution["angles_deg"])
        p, d = pose["position_mm"], pose["direction"]
        self.assertLess(d[2], 0)
        distance = -p[2] / d[2]
        hit = tuple(a + distance*b for a, b in zip(p, d))
        self.assertLess(math.dist(hit, (360, 0, 0)), 1e-6)
        self.assertLess(solution["rounded_raw_position_error_mm"], 1)

    def test_invalid_inputs(self):
        for value in (float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                self.arm.inverse((value, 0, 100), 0)
        for elevation in (0, -30, 91):
            with self.assertRaises(ValueError):
                self.arm.table_inverse((350, 0), elevation, 50)
        with self.assertRaises(IKError):
            self.arm.table_inverse((10, 0), 45, 100)


if __name__ == "__main__":
    unittest.main()
