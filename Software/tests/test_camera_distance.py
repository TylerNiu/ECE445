import math
import unittest

from lamp_kinematics.model import Arm, IKError
from lamp_kinematics.planning import plan_table, plan_table_auto
from lamp_kinematics.safety import SafetyModel


class CameraDistanceTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load(); self.safety = SafetyModel(self.arm)
    def test_exact_distance_sets_camera_height_and_position(self):
        distance = math.sqrt(20000)
        plan = plan_table(self.arm, self.safety, self.arm.home, (360, 0), 45, 0,
                          distance_mm=distance, independent=True)
        self.assertTrue(plan['distance_fixed'])
        self.assertFalse(plan['height_automatic'])
        self.assertAlmostEqual(plan['height_mm'], 100)
        self.assertAlmostEqual(plan['source_target_mm'][0], 260)
        self.assertAlmostEqual(math.dist(plan['source_target_mm'], plan['table_target_mm']), distance)
        self.assertLess(abs(plan['rounded_camera_target_distance_mm']-distance), 1)
    def test_angle_substitution_preserves_distance_and_target(self):
        plan = plan_table_auto(self.arm, self.safety, self.arm.home, (360, 0), 45, 45,
                               distance_mm=200, independent=True)
        self.assertTrue(plan['angles_adjusted'])
        self.assertEqual(plan['table_target_mm'], (360, 0, 0))
        self.assertEqual(plan['requested_camera_target_distance_mm'], 200)
        self.assertAlmostEqual(plan['camera_target_distance_mm'], 200)
        self.assertAlmostEqual(math.dist(plan['source_target_mm'], plan['table_target_mm']), 200)
        self.assertAlmostEqual(plan['height_mm'], 200*math.sin(math.radians(plan['elevation_deg'])))
    def test_invalid_or_conflicting_distance_is_rejected(self):
        for distance in (-1, 0, 5, float('nan'), float('inf')):
            with self.subTest(distance=distance), self.assertRaises(ValueError):
                plan_table_auto(self.arm, self.safety, self.arm.home, (360, 0), 45, 0, distance_mm=distance)
        with self.assertRaisesRegex(IKError, 'not both'):
            plan_table(self.arm, self.safety, self.arm.home, (360, 0), 45, 0, height=100, distance_mm=200)
    def test_unreachable_fixed_distance_is_not_silently_changed(self):
        with self.assertRaisesRegex(IKError, 'distance=10000'):
            plan_table_auto(self.arm, self.safety, self.arm.home, (360, 0), 45, 0, distance_mm=10000)
