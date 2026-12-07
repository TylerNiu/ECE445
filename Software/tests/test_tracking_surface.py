import math
import unittest

from lamp_kinematics.model import Arm
from lamp_kinematics.planning import plan_spatial, plan_sphere_min_travel, table_observation
from lamp_kinematics.safety import SafetyModel
from lamp_kinematics.tracking_surface import TrackingSurface
from lamp_kinematics.follow import FingerTarget


class TrackingSurfaceTests(unittest.TestCase):
    def test_table_takes_priority_and_dome_meets_edge(self):
        surface = TrackingSurface(100, 100, 20)
        origin = (0, 0, 70)
        for x, expected in ((99.9, 'table'), (100.1, 'sphere')):
            norm = math.hypot(x, 50)
            point, kind = surface.intersect(origin, (x/norm, 0, -50/norm))
            self.assertEqual(kind, expected)
            self.assertLess(math.dist(point, (100, 0, 20)), .15)

    def test_uplooking_ray_uses_forward_sphere_hit_and_can_miss(self):
        surface = TrackingSurface(100, 160)
        self.assertEqual(surface.intersect((0, 0, 60), (0, 0, 1)), ((0, 0, 160), 'sphere'))
        self.assertEqual(surface.intersect((0, 0, 200), (0, 0, -1)), ((0, 0, 0), 'table'))
        with self.assertRaisesRegex(ValueError, 'misses'):
            surface.intersect((0, 0, 200), (0, 0, 1))

    def test_smoothing_stays_on_sphere(self):
        surface = TrackingSurface(100, 160)
        target = FingerTarget()
        for i in range(3):
            x = 10*i
            target.update({'surface': 'sphere', 'point_mm': (x, 0, math.sqrt(160**2-x*x)),
                           'captured_at': 1+i*.1}, surface)
        point, _, _, _ = target.read(1.2)
        self.assertAlmostEqual(math.dist(point, (0, 0, 0)), 160)
        target.update({'surface': 'table', 'point_mm': (0, 0, 0), 'captured_at': 1.3}, surface)
        with self.assertRaisesRegex(ValueError, 'confirmed'):
            target.read(1.3)

    def test_selected_surface_never_falls_back_to_other_surface(self):
        surface = TrackingSurface(100, 160)
        down = (0, 0, -1)
        self.assertEqual(surface.intersect((0, 0, 100), down, mode='table'),
                         ((0, 0, 0), 'table'))
        self.assertEqual(surface.intersect((0, 0, 200), down, mode='sphere'),
                         ((0, 0, 160), 'sphere'))
        with self.assertRaisesRegex(ValueError, 'tabletop'):
            surface.intersect((0, 0, 100), (0, 0, 1), mode='table')

    def test_spatial_ik_recovers_valid_upward_aim_at_fixed_distance(self):
        arm = Arm.load()
        safety = SafetyModel(arm)
        raw = arm.angles_to_raw(arm.public_angles((0, 60, -45, 10)))
        live = table_observation(arm, raw)
        self.assertLess(live['elevation_deg'], 0)
        distance = 75
        point = tuple(x+distance*d for x, d in zip(live['position_mm'], live['direction']))
        plan = plan_spatial(arm, safety, raw, point, live['elevation_deg'], live['azimuth_deg'],
                            auto_angles=False, distance_mm=distance, independent=True)
        self.assertEqual(plan['end'], raw)
        self.assertEqual(plan['target_mm'], point)
        self.assertAlmostEqual(plan['rounded_camera_target_distance_mm'], distance)
        self.assertAlmostEqual(plan['rounded_spot_error_mm'], 0.)

    def test_sphere_min_travel_keeps_a_pose_already_aimed_at_the_target(self):
        arm = Arm.load()
        safety = SafetyModel(arm)
        raw = arm.angles_to_raw(arm.public_angles((0, 60, -45, 10)))
        pose = arm.forward(arm.raw_to_angles(raw))
        distance = 75.
        point = tuple(p+distance*d for p, d in zip(pose['position_mm'], pose['direction']))
        plan = plan_sphere_min_travel(arm, safety, raw, point, 135., distance_mm=distance, auto_angles=True)
        self.assertEqual(plan['end'], raw)
        self.assertEqual(plan['total_motor_travel_deg'], 0)
        self.assertAlmostEqual(plan['camera_target_distance_mm'], distance)
