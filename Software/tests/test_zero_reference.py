from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from lamp_kinematics.model import Arm
from lamp_kinematics.camera_calibration import camera_geometry, moving_camera_ray
from lamp_kinematics.zero_reference import zero_home_model, migrate_zero_home


class ZeroReferenceTests(unittest.TestCase):
    def setUp(self):
        current = Arm.load()
        self.old = replace(current, home_angles=(0, 90, 0, 0), geometry_offsets=(0, 0, 0, 0))
        self.new = zero_home_model(self.old)

    def test_raw_home_and_all_joint_geometry_and_ik_are_preserved(self):
        self.assertEqual(self.new.raw_to_angles(self.new.home), (0, 0, 0, 0))
        self.assertEqual(self.new.angles_to_raw((0, 0, 0, 0)), self.old.home)
        for raw in (self.old.home, (2984, 731, 1525, 2100), (2940, 1000, 2000, 1400)):
            before = self.old.forward(self.old.raw_to_angles(raw))
            after = self.new.forward(self.new.raw_to_angles(raw))
            self.assertLess(math.dist(before['position_mm'], after['position_mm']), 1e-9)
            self.assertLess(math.dist(before['direction'], after['direction']), 1e-9)
            result = self.new.inverse(after['position_mm'], after['pitch_deg'], self.new.raw_to_angles(raw))
            self.assertEqual(result[0]['raw_preview'], raw)
        self.assertEqual(self.new.low, self.old.low)
        self.assertEqual(self.new.high, self.old.high)

    def test_camera_head_frame_does_not_rotate_when_public_angles_are_rebased(self):
        raw = (2984, 731, 1525, 2100)
        fit = {'kind': 'head_ray_fit', 'geometry': camera_geometry(self.old), 'table_z': 0,
               'pixel_to_head_ray': [[0, 0, 1], [0, 1, 0], [1, 0, 0]]}
        before = moving_camera_ray(fit, self.old, raw, [0, 0])
        fit['geometry'] = camera_geometry(self.new)
        after = moving_camera_ray(fit, self.new, raw, [0, 0])
        self.assertLess(math.dist(before['point_mm'], after['point_mm']), 1e-9)

    def test_migration_backs_up_and_preserves_fitted_ray_matrix_and_raw_positions(self):
        data = json.loads(Path('config/arm.json').read_text())
        data['joint_home_angles_deg'] = [0, 90, 0, 0]
        data.pop('joint_geometry_offsets_deg', None)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'arm.json'; path.write_text(json.dumps(data))
            fit_path = Path(directory)/'camera-ray-fit.json'
            matrix = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
            fit_path.write_text(json.dumps({'geometry': camera_geometry(Arm.load(path)), 'pixel_to_head_ray': matrix}))
            new = migrate_zero_home(path, fit_path)
            self.assertEqual(Arm.load(path).home_angles, (0, 0, 0, 0))
            self.assertEqual(new.home, self.old.home)
            self.assertEqual(json.loads(fit_path.read_text())['pixel_to_head_ray'], matrix)
            self.assertEqual(len(list((path.parent/'history').glob('*.json'))), 2)
