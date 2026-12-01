"""Regression: a green measured pose must survive FK -> table beam -> IK."""
import math
from dataclasses import replace
import random
import unittest

from lamp_kinematics import Arm, IKError
from lamp_kinematics.planning import plan_table, plan_table_auto, table_observation
from lamp_kinematics.safety import SafetyModel


class LivePoseIKTests(unittest.TestCase):
    # Read-only COM12 snapshot from the reported failing posture. No hardware is
    # opened in these tests. The camera lies behind the oriented base-yaw axis.
    RAW = (2984, 731, 1525, 2100)

    def setUp(self):
        current = Arm.load()
        # This file replays a recorded pose; operator HOME realignments must
        # not silently change the historical expected FK coordinates.
        home = (2964, 850, 2057, 1291)
        delta = tuple(a-b for a, b in zip(home, current.home))
        self.arm = replace(current, home=home,
                           low=(1975, 93, 1236, 1006), high=(3909, 1685, 2942, 2257))
        self.safety = SafetyModel.load(self.arm)
        self.live = table_observation(self.arm, self.RAW)

    def test_snapshot_is_safe_and_has_negative_signed_radius(self):
        self.safety.check_raw(self.RAW)
        p = self.live["position_mm"]
        yaw = math.radians(self.live["yaw_deg"])
        self.assertLess(p[0]*math.cos(yaw)+p[1]*math.sin(yaw), 0)
        self.assertAlmostEqual(p[2], 275.97146602657824)
        self.assertAlmostEqual(self.live["table_hit_mm"][0], -523.5075152389963)

    def test_inverse_recovers_opposite_side_and_full_direction(self):
        solutions = self.arm.inverse(self.live["position_mm"], self.live["pitch_deg"],
                                     self.live["angles_deg"])
        self.assertEqual(solutions[0]["raw_preview"], self.RAW)
        fixed_yaw = self.arm.inverse(self.live["position_mm"], self.live["pitch_deg"],
                                    self.live["angles_deg"], yaw_deg=self.live["yaw_deg"])
        self.assertEqual(fixed_yaw[0]["raw_preview"], self.RAW)
        for s in fixed_yaw:
            self.assertLess(math.dist(self.arm.forward(s["angles_deg"])["direction"],
                                      self.live["direction"]), 1e-9)

    def test_table_ik_reproduces_measured_pose_with_fixed_or_auto_height(self):
        for height in (self.live["position_mm"][2], None):
            plan = plan_table(self.arm, self.safety, self.RAW,
                              self.live["table_hit_mm"][:2], self.live["elevation_deg"],
                              self.live["azimuth_deg"], height)
            self.assertEqual(plan["end"], self.RAW)
            self.assertLess(plan["rounded_spot_error_mm"], 1e-9)
            self.assertEqual(plan["height_automatic"], height is None)

    def test_arbitrary_fixed_height_is_an_additional_constraint(self):
        with self.assertRaisesRegex(IKError, "fixed source Z=100"):
            plan_table(self.arm, self.safety, self.RAW, self.live["table_hit_mm"][:2],
                       self.live["elevation_deg"], self.live["azimuth_deg"], 100)

    def test_command_line_table_solver_also_recovers_behind_base_pose(self):
        result = self.arm.table_inverse(self.live["table_hit_mm"][:2], self.live["elevation_deg"],
                                        self.live["position_mm"][2], self.live["angles_deg"])
        self.assertEqual(result["solutions"][0]["raw_preview"], self.RAW)

    def test_copy_fields_precision_preserves_round_trip(self):
        xy = tuple(float(f"{v:.9f}") for v in self.live["table_hit_mm"][:2])
        plan = plan_table(self.arm, self.safety, self.RAW, xy,
                          float(f"{self.live['elevation_deg']:.9f}"),
                          float(f"{self.live['azimuth_deg']:.9f}"))
        self.assertEqual(plan["end"], self.RAW)

    def test_auto_angles_and_height_keep_the_requested_dot(self):
        plan = plan_table_auto(self.arm, self.safety, self.RAW,
                              self.live["table_hit_mm"][:2], 45, 0)
        self.assertEqual(plan["table_target_mm"], self.live["table_hit_mm"])
        self.assertTrue(plan["height_automatic"])
        self.assertLess(plan["rounded_spot_error_mm"], 2)
        self.safety.validate_path(self.live["angles_deg"], plan["angles_deg"])
        self.safety.validate_raw_transition(plan["end"], plan["end"], plan["end"])

    def test_safe_downward_pose_round_trips_across_both_sides(self):
        rng = random.Random(445100)
        checked, negative = 0, 0
        for _ in range(1500):
            raw = tuple(rng.randint(lo+4, hi-4) % 4096 for lo, hi in zip(self.arm.low, self.arm.high))
            try:
                self.safety.check_raw(raw)
                self.safety.validate_raw_transition(raw, raw, raw)
            except ValueError:
                continue
            live = table_observation(self.arm, raw)
            if live["direction"][2] >= -.1:
                continue
            plan = plan_table(self.arm, self.safety, raw, live["table_hit_mm"][:2],
                              live["elevation_deg"], live["azimuth_deg"])
            self.assertEqual(plan["end"], raw)
            self.assertLess(plan["rounded_spot_error_mm"], 1e-7)
            p = live["position_mm"]
            yaw = math.radians(live["yaw_deg"])
            negative += p[0]*math.cos(yaw)+p[1]*math.sin(yaw) < 0
            checked += 1
            if checked >= 30 and negative >= 5:
                break
        self.assertGreaterEqual(checked, 30)
        self.assertGreaterEqual(negative, 5)

    def test_upward_beam_has_no_forward_table_intersection(self):
        self.assertIsNone(table_observation(self.arm, self.arm.home)["table_hit_mm"])

    def test_explicit_yaw_must_contain_source(self):
        with self.assertRaisesRegex(IKError, "yaw plane"):
            self.arm.inverse(self.live["position_mm"], self.live["pitch_deg"], yaw_deg=45)


if __name__ == "__main__":
    unittest.main()
