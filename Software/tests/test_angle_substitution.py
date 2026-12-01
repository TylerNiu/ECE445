"""Fallback preserves target/height and still requires the shared safety guard."""
import unittest

from lamp_kinematics import Arm, IKError
from lamp_kinematics.planning import plan_table, plan_table_auto
from lamp_kinematics.safety import SafetyModel, SafetyViolation


class AngleSubstitutionTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()
        self.safety = SafetyModel.load(self.arm)

    def test_exact_feasible_request_is_not_changed(self):
        plan = plan_table_auto(self.arm, self.safety, self.arm.home, (360, 0), 45, 0, 100)
        self.assertFalse(plan["angles_adjusted"])
        self.assertEqual((plan["elevation_deg"], plan["azimuth_deg"]), (45, 0))

    def test_impossible_azimuth_gets_a_safe_visible_substitute(self):
        with self.assertRaises(IKError):
            plan_table(self.arm, self.safety, self.arm.home, (360, 0), 45, 45, 100)
        plan = plan_table_auto(self.arm, self.safety, self.arm.home, (360, 0), 45, 45, 100)
        self.assertTrue(plan["angles_adjusted"])
        self.assertEqual(plan["table_target_mm"], (360, 0, 0))
        self.assertEqual(plan["height_mm"], 100)
        self.assertEqual(plan["requested_azimuth_deg"], 45)
        self.assertLess(plan["rounded_spot_error_mm"], 1)
        self.safety.validate_path(self.arm.home_angles, plan["angles_deg"])

    def test_unreachable_target_is_not_moved_silently(self):
        with self.assertRaisesRegex(IKError, "No safe angle substitute"):
            plan_table_auto(self.arm, self.safety, self.arm.home, (1e6, 0), 45, 45, 100)

    def test_invalid_current_pose_is_not_hidden_by_search(self):
        strict = SafetyModel(self.arm, floor_clearance=200)
        with self.assertRaises(SafetyViolation):
            plan_table_auto(self.arm, strict, self.arm.home, (360, 0), 45, 45, 300)

    def test_search_can_be_cancelled_before_planning(self):
        with self.assertRaisesRegex(IKError, "cancelled"):
            plan_table_auto(self.arm, self.safety, self.arm.home, (360, 0), 45, 45, 100,
                            cancelled=lambda: True)
