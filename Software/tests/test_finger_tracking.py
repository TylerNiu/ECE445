"""Index plotting must remain read-only and discard lost/stale detections."""
import time
from dataclasses import replace
import tkinter as tk
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

from PIL import Image

from lamp_kinematics.alignment_view import AlignmentWindow
from lamp_kinematics.camera_calibration import arm_signature, moving_camera_ray, fitted_camera_parameters
from lamp_kinematics.finger_tracking import pose_at, project_fingertip
from lamp_kinematics.model import Arm


class FingerTrackingTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()
        self.raw = self.arm.angles_to_raw(self.arm.public_angles((0, 100, 40, 70)))
        self.cal = dict(arm=arm_signature(self.arm), homography=[[1, 0, -400], [0, 1, -240], [0, 0, 1]],
                        pixels=[[100, 100], [500, 100], [500, 400], [100, 400]], table_z=0,
                        reference_raw=self.raw, reference_pose=self.arm.forward(self.arm.raw_to_angles(self.raw)),
                        image_size=[640, 480], camera={'X-Rotation-Deg': '180'})

    def project(self, detection=None, **kw):
        args = dict(calibration=self.cal, arm=self.arm, samples=[(9.9, self.raw), (10.1, self.raw)],
                    detection=detection or {'state': 'found', 'pixel': [320, 240]}, image_size=[640, 480],
                    rotation='180', captured_at=10., now=10.2)
        args.update(kw)
        return project_fingertip(**args)

    def test_stationary_pixel_matches_validated_mapping(self):
        ray = self.project()
        self.assertAlmostEqual(ray['point_mm'][0], -80)
        self.assertAlmostEqual(ray['point_mm'][1], 0)
        self.assertAlmostEqual(ray['point_mm'][2], 0)

    def test_fitted_parameters_are_home_independent_without_table_marks(self):
        fit = fitted_camera_parameters(self.cal, self.arm)
        delta = (5, -3, 4, 2)
        new = replace(self.arm, home=tuple(a+d for a, d in zip(self.arm.home, delta)))
        for key in ('pixels', 'survey', 'homography', 'reference_raw', 'reference_pose'):
            self.assertNotIn(key, fit)
        before = moving_camera_ray(self.cal, self.arm, self.raw, [320, 240])
        after = moving_camera_ray(fit, new, [a+d for a, d in zip(self.raw, delta)], [320, 240])
        for a, b in zip(before['point_mm'], after['point_mm']):
            self.assertAlmostEqual(a, b, places=9)
        with self.assertRaisesRegex(ValueError, 'geometry'):
            moving_camera_ray(fit, replace(new, height=new.height+1), self.raw, [320, 240])

    def test_moving_pose_interpolation_and_stale_encoder_rejection(self):
        other = tuple(r+10 for r in self.raw)
        samples = [(9.9, self.raw), (10.1, other)]
        expected = tuple(r+5 for r in self.raw)
        self.assertEqual(pose_at(samples, 10), expected)
        ray = self.project(samples=samples)
        direct = moving_camera_ray(self.cal, self.arm, expected, [320, 240])
        self.assertEqual(ray['point_mm'], direct['point_mm'])
        with self.assertRaisesRegex(ValueError, 'feedback'):
            self.project(samples=[(8, self.raw)])

    def test_no_hand_multiple_hands_bad_pixels_and_stale_frames_are_refused(self):
        for state in ('no_hand', 'multiple_hands', 'disabled', 'unavailable'):
            with self.subTest(state=state), self.assertRaises(ValueError):
                self.project({'state': state})
        for pixel in ([float('nan'), 10], [650, 200], [10]):
            with self.subTest(pixel=pixel), self.assertRaises(ValueError):
                self.project({'state': 'found', 'pixel': pixel})
        for kw in (dict(now=11), dict(rotation='0'), dict(image_size=[320, 240])):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                self.project(**kw)

    def test_gui_plots_then_clears_on_hand_loss_without_requesting_motor_commands(self):
        import json
        root = tk.Tk(); root.withdraw()
        plotted, requests = [], []
        try:
            with patch.object(AlignmentWindow, 'connect', lambda self: None):
                window = AlignmentWindow(root, self.arm, 0, requests.append, lambda *a: None,
                                         lambda *a: None, on_finger=plotted.append)
            window.window.withdraw()
            now = time.monotonic()
            window.latest = Image.new('RGB', (640, 480))
            window.session = self.cal
            window.samples.extend([(now-.1, self.raw), (now, self.raw)])
            window.frame_meta = {'X-Rotation-Deg': '180', 'captured_at': now-.05,
                                 'X-Index-Fingertip': json.dumps({'state': 'found', 'pixel': [320, 240]})}
            window.update_finger()
            self.assertIsNotNone(plotted[-1])
            window.frame_meta['X-Index-Fingertip'] = '{"state":"no_hand"}'
            window.update_finger()
            self.assertIsNone(plotted[-1])
            self.assertEqual(requests, [])
        finally:
            root.destroy()

    def test_gui_loads_only_parameters_and_keeps_them_after_home_alignment(self):
        import json
        root = tk.Tk(); root.withdraw()
        try:
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory)/'camera-ray-fit.json'
                path.write_text(json.dumps(fitted_camera_parameters(self.cal, self.arm)))
                plots = []
                with patch.object(AlignmentWindow, 'connect', lambda self: None):
                    window = AlignmentWindow(root, self.arm, 0, lambda *a: self.fail('Unexpected motor request'),
                                             lambda *a: plots.append(a), lambda *a: None)
                window.load_path(path)
                self.assertEqual(window.display_mode, 'live')
                self.assertIsNone(window.reference)
                new = replace(self.arm, home=tuple(r+2 for r in self.arm.home))
                self.assertTrue(window.reset_for_home(new))
                self.assertEqual(plots[-1], ({}, None))
                saved = json.loads(path.read_text())
                self.assertIn('pixel_to_head_ray', saved)
                self.assertNotIn('pixels', saved)
                self.assertNotIn('reference_raw', saved)
        finally:
            root.destroy()
