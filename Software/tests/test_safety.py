"""Adversarial workspace, centerline collision, continuous path and planning checks."""
from dataclasses import replace
import math
import subprocess
import sys
import unittest
from unittest.mock import patch

from lamp_kinematics import Arm, IKError
from lamp_kinematics.arm_view import project, unproject_table
from lamp_kinematics.motion import execute
from lamp_kinematics.planning import plan_table
from lamp_kinematics.safety import SafetyModel, SafetyViolation, segment_distance
from test_motion_execution import Plant


class SafetyTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()
        self.guard = SafetyModel.load(self.arm)

    def test_midsegment_crossing_not_just_endpoint_collision(self):
        self.assertAlmostEqual(segment_distance((0, 0, 20), (100, 0, 20),
                                                 (50, -50, 20), (50, 50, 20)), 0)
        self.assertAlmostEqual(segment_distance((0, 0, 0), (10, 0, 0),
                                                 (4, 3, 0), (6, 3, 0)), 3)
        self.assertAlmostEqual(segment_distance((0, 0, 0), (0, 0, 0),
                                                 (3, 0, 0), (4, 0, 0)), 3)

    def broad_arm(self):
        return replace(self.arm, home=(2048,)*4, low=(0,)*4, high=(4095,)*4,
                       signs=(1,)*4, home_angles=(0,)*4, geometry_offsets=(0,)*4)

    def test_floor_applies_to_links_but_allows_fixed_base_on_table(self):
        self.guard.check_raw(self.arm.home)
        guard = SafetyModel(self.broad_arm())
        with self.assertRaisesRegex(SafetyViolation, "tabletop"):
            guard.check_pose((0, -90, 0, 0))

    def test_nonadjacent_forearm_base_collision(self):
        arm = replace(self.broad_arm(), lengths=(100, 100, 50))
        with self.assertRaisesRegex(SafetyViolation, "collision"):
            SafetyModel(arm).check_pose((0, 0, 175, 0))

    def test_safe_endpoints_do_not_prove_safe_swept_path(self):
        guard = SafetyModel(self.broad_arm())
        a, b = (0, -170, 0, 0), (0, 170, 0, 0)
        guard.check_pose(a)
        guard.check_pose(b)
        with self.assertRaises(SafetyViolation):
            guard.validate_path(a, b)

    def test_preview_preserves_target_angles_and_validates_path(self):
        plan = plan_table(self.arm, self.guard, self.arm.home, (360, 0), 45, 0, 100)
        self.assertGreater(plan["certified_path_intervals"], 0)
        self.assertLess(plan["rounded_spot_error_mm"], 1)
        for step in range(101):
            a = step/100
            q = tuple(x+(y-x)*a for x, y in zip(self.arm.home_angles, plan["angles_deg"]))
            self.guard.check_pose(q)

    def test_impossible_fixed_azimuth_is_rejected_without_substitution(self):
        with self.assertRaisesRegex(IKError, "azimuth"):
            plan_table(self.arm, self.guard, self.arm.home, (360, 0), 45, 45, 100)

    def test_stale_or_unsafe_synthetic_plan_cannot_write_motors(self):
        plant = Plant()
        raw = tuple(map(round, plant.positions))
        # Overly restrictive floor forces an unsafe initial pose.
        guard = SafetyModel(plant.arm, floor_clearance=200)
        with self.assertRaises(SafetyViolation):
            execute(plant, plant.arm, {"start": raw, "end": raw}, plant, lambda s: None, safety=guard)
        self.assertEqual(plant.writes, [])

    def test_runtime_safety_violation_stops_and_holds(self):
        plant = Plant()
        from lamp_kinematics.motion import plan_test
        plan = plan_test(plant.arm, tuple(map(round, plant.positions)), .2)

        class RuntimeGuard(SafetyModel):
            def check_raw(self, raw):
                if plant.time >= .7:
                    raise SafetyViolation("Injected runtime boundary violation")
                super().check_raw(raw)
        with patch("lamp_kinematics.motion.time.monotonic", plant.monotonic):
            with self.assertRaisesRegex(SafetyViolation, "runtime"):
                execute(plant, plant.arm, plan, plant, lambda s: None, safety=RuntimeGuard(plant.arm))
        self.assertTrue(plant.stopped)
        self.assertEqual(plant.goals, list(map(round, plant.positions)))
        self.assertFalse(any(t >= .7 and kind == "goal" for t, kind, _, _ in plant.writes))

    def test_picking_table_pixel_round_trip(self):
        for az, el in ((-65, 25), (-90, 90), (30, 45)):
            p = (123, -45, 0)
            uv = project(p, az, el)
            self.assertLess(math.dist(unproject_table(*uv, az, el), p), 1e-8)
        with self.assertRaises(ValueError):
            unproject_table(0, 0, 0, 0)

    def test_headless_import_does_not_require_tk(self):
        result = subprocess.run([sys.executable, "-c",
            "import sys; sys.modules['tkinter']=None; from lamp_kinematics.motion import execute; from lamp_kinematics.safety import SafetyModel"],
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
