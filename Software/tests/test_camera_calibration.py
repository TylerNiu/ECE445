"""Pixel/table geometry and the read-only four-mark alignment sequence."""
import json
from dataclasses import replace
import math
import os
from pathlib import Path
import tempfile
import time
import tkinter as tk
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from lamp_kinematics import Arm
from lamp_kinematics.alignment_view import AlignmentWindow
from lamp_kinematics.camera_calibration import (canvas_to_image, fit_mapping, image_to_canvas,
                                                arm_signature, head_rotation, map_pixel,
                                                moving_camera_ray, reference_ray, survey_point)
from lamp_kinematics.planning import table_observation


class CameraGeometryTests(unittest.TestCase):
    def moving_fixture(self):
        arm = Arm.load()
        q = arm.public_angles((0, 100, 40, 70))
        raw = arm.angles_to_raw(q)
        q = arm.raw_to_angles(raw)
        # Independent pinhole camera with a fixed, nonzero mounting roll.
        k = np.array([[430., 0., 319.5], [0., 410., 239.5], [0., 0., 1.]])
        a = math.radians(8)
        roll = np.array([[1., 0., 0.], [0., math.cos(a), -math.sin(a)], [0., math.sin(a), math.cos(a)]])
        mount = roll @ np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
        rotation = head_rotation(arm.geometric_angles(q)) @ mount
        origin = np.array(arm.forward(q)['position_mm'])
        pixels = [(210, 150), (430, 150), (430, 330), (210, 330)]
        points = []
        for p in pixels:
            d = rotation @ np.linalg.solve(k, np.array([*p, 1.]))
            points.append((origin-origin[2]/d[2]*d)[:2].tolist())
        calibration = {'arm': arm_signature(arm), 'homography': fit_mapping(pixels, points),
                       'pixels': pixels, 'reference_raw': raw, 'table_z': 0.,
                       'reference_pose': arm.forward(q)}
        return arm, k, mount, calibration

    def test_same_world_point_is_recovered_after_camera_translation_and_rotation(self):
        arm, k, mount, calibration = self.moving_fixture()
        world = np.array([*map_pixel(calibration['homography'], (315, 240)), 0.])
        for q in ((10, 105, 35, 72), (-12, 94, 44, 74), (5, 110, 35, 65)):
            raw = arm.angles_to_raw(arm.public_angles(q))
            # Use quantized actual angles, just as the physical encoder would.
            actual_q = arm.raw_to_angles(raw)
            origin = np.array(arm.forward(actual_q)['position_mm'])
            rotation = head_rotation(arm.geometric_angles(actual_q)) @ mount
            camera_point = rotation.T @ (world-origin)
            self.assertGreater(camera_point[2], 0)
            projected = k @ camera_point
            pixel = (projected[:2]/projected[2]).tolist()
            result = moving_camera_ray(calibration, arm, raw, pixel)
            self.assertLess(math.dist(world, result['point_mm']), 1e-7)
            self.assertLess(math.dist(origin, result['origin_mm']), 1e-9)

    def test_reference_pose_mapping_is_unchanged(self):
        arm, _, _, c = self.moving_fixture()
        for p in ((319.5, 239.5), (210, 150), (400, 300)):
            ray = moving_camera_ray(c, arm, c['reference_raw'], p)
            self.assertLess(math.dist(ray['point_mm'][:2], map_pixel(c['homography'], p)), 1e-7)

    def test_changed_home_rejects_old_moving_calibration(self):
        arm, _, _, c = self.moving_fixture()
        changed = replace(arm, home=tuple(h+1 for h in arm.home))
        with self.assertRaisesRegex(ValueError, 'arm reference'):
            moving_camera_ray(c, changed, c['reference_raw'], (320, 240))

    def test_four_points_recover_independent_projective_mapping(self):
        pixels = [(20, 30), (610, 25), (600, 450), (30, 440)]
        known = [[.7, .1, -300], [.05, -.9, 220], [.0002, -.0003, 1]]
        world = [map_pixel(known, p) for p in pixels]
        fitted = fit_mapping(pixels, world)
        for p in [*pixels, (320, 240), (100, 300)]:
            self.assertLess(math.dist(map_pixel(fitted, p), map_pixel(known, p)), 1e-7)

    def test_degenerate_and_crossed_mark_orders_are_rejected(self):
        good = [(0, 0), (1, 0), (1, 1), (0, 1)]
        for bad in ([(0, 0), (1, 0), (2, 0), (3, 0)], [(0, 0), (1, 1), (1, 0), (0, 1)]):
            with self.assertRaises(ValueError):
                fit_mapping(bad, good)

    def test_reference_ray_intersects_requested_table_point(self):
        ray = reference_ray(np.eye(3).tolist(), (50, 70), (20, 30, 100))
        self.assertAlmostEqual(sum(x*x for x in ray['direction']), 1)
        self.assertEqual(ray['point_mm'], [50, 70, 0])
        self.assertLess(ray['direction'][2], 0)

    def test_letterboxed_pixel_mapping_preserves_center(self):
        for size in ((640, 480), (800, 500), (400, 800)):
            for pixel in ((0, 0), (319.5, 239.5), (639, 479)):
                mapped = image_to_canvas(pixel, (640, 480), size)
                self.assertLess(math.dist(canvas_to_image(mapped, (640, 480), size), pixel), 1e-8)
            self.assertEqual(image_to_canvas((319.5, 239.5), (640, 480), size), (size[0]/2, size[1]/2))

    def test_survey_uses_actual_pose_and_rejects_upward_center_ray(self):
        # Replay this recorded pose independently of later operator re-homing.
        arm = replace(Arm.load(), home=(2964, 850, 2057, 1291),
                      home_angles=(0, 90, 0, 0), geometry_offsets=(0, 0, 0, 0), signs=(-1, -1, -1, 1))
        p = survey_point(arm, (2984, 731, 1525, 2100))
        self.assertAlmostEqual(p['table_hit_mm'][0], -523.5075152389963)
        with self.assertRaises(ValueError):
            survey_point(arm, arm.home)

    def test_read_only_survey_can_be_outside_movement_limits(self):
        arm = Arm.load()
        raw = (arm.low[0]-10, 731, 1525, 2100)
        with self.assertRaises(ValueError):
            table_observation(arm, raw)  # Normal motion/readback validation remains strict.
        measured = survey_point(arm, raw)
        self.assertIsNotNone(measured['table_hit_mm'])
        self.assertAlmostEqual(measured['table_hit_mm'][2], 0)


class AlignmentWorkflowTests(unittest.TestCase):
    def test_reference_four_clicks_four_pose_reads_fit_save_and_plot(self):
        root = tk.Tk()
        root.withdraw()
        arm = Arm.load()
        raw = (2984, 731, 1525, 2100)
        pose = table_observation(arm, raw)
        requests, plots = [], []
        previous = Path.cwd()
        with tempfile.TemporaryDirectory() as directory:
            try:
                os.chdir(directory)
                with patch.object(AlignmentWindow, 'connect', lambda self: None):
                    window = AlignmentWindow(root, arm, 0, lambda r: requests.append(r) or True,
                                             lambda dots, origin: plots.append(dots), lambda ray: None)
                window.window.withdraw()
                window.latest = Image.new('RGB', (640, 480), 'white')
                window.frame_meta = {'X-Rotation-Deg': '180', 'X-Lens-Position': '2', 'X-Frame-Id': '10'}
                def stable():
                    now = time.monotonic()
                    window.latest_at = window.frame_changed_at = now
                    window.samples.clear()
                    for dt in (.8, .6, .4, .2, 0):
                        window.samples.append((now-dt, raw))
                stable()
                window.sample('reference')
                self.assertEqual(requests[-1]['kind'], 'reference')
                window.receive_sample({'request': requests[-1], 'raw': raw, 'pose': pose})
                pixels = [(30, 30), (600, 30), (600, 440), (30, 440)]
                for p in pixels:
                    pos = image_to_canvas(p, (640, 480), (window.canvas.winfo_width(), window.canvas.winfo_height()))
                    class Event:
                        x, y = pos
                    window.click(Event())
                self.assertEqual(len(window.session['pixels']), 4)
                self.assertEqual(window.display_mode, 'live')
                for i, point in enumerate(((100, 100, 0), (200, 100, 0), (200, 200, 0), (100, 200, 0))):
                    stable()
                    window.sample('point', i)
                    window.receive_sample({'request': requests[-1], 'raw': raw,
                                           'pose': {**pose, 'table_hit_mm': point}})
                window.fit()
                self.assertIsNotNone(window.session['homography'])
                saved = json.loads((window.directory/'alignment.json').read_text())
                self.assertEqual(saved['reference_raw'], list(raw))
                self.assertEqual(len(saved['survey']), 4)
                self.assertTrue((window.directory/'reference.png').is_file())
                self.assertEqual(set(plots[-1]), {'P1', 'P2', 'P3', 'P4'})
                self.assertEqual([r['kind'] for r in requests], ['reference', 'point', 'point', 'point', 'point'])
                self.assertLess(math.dist(map_pixel(saved['homography'], (315, 235)), (150, 150)), 1e-6)
                baseline = reference_ray(saved['homography'], (315, 235), pose['position_mm'])
                window.record_test(baseline, (315, 235), raw, window.frame_meta, window.reference)
                second = {**baseline, 'point_mm': [baseline['point_mm'][0]+3, baseline['point_mm'][1]+4, 0]}
                window.record_test(second, (320, 240), raw, window.frame_meta, window.reference, view='live')
                latest = json.loads((window.directory/'alignment.json').read_text())
                self.assertAlmostEqual(latest['click_tests'][-1]['difference_mm']['distance'], 5)
                self.assertIn('5.00 mm', window.test_info.get())
                self.assertEqual(latest['click_tests'][-1]['view'], 'live')
                self.assertTrue((window.directory/latest['click_tests'][0]['image']).is_file())
                window.new_comparison()
                self.assertIsNone(window.baseline)
                window.closed.set()
                window.window.destroy()
            finally:
                os.chdir(previous)
                root.destroy()

    def test_moving_or_stale_arm_cannot_be_recorded(self):
        root = tk.Tk()
        root.withdraw()
        try:
            with patch.object(AlignmentWindow, 'connect', lambda self: None):
                window = AlignmentWindow(root, Arm.load(), 0, lambda d: self.fail('Must not request pose'),
                                         lambda *a: None, lambda *a: None)
            window.window.withdraw()
            window.latest = Image.new('RGB', (640, 480))
            now = time.monotonic()
            window.latest_at = window.frame_changed_at = now
            window.samples.extend((now-dt, (2964, 850+round(10*dt), 2057, 1291)) for dt in (.8, .6, .4, .2, 0))
            window.sample('reference')
            self.assertIn('moving', window.status.get())
            window.samples.clear()
            window.sample('reference')
            self.assertIn('feedback', window.status.get())
            window.closed.set()
            window.window.destroy()
        finally:
            root.destroy()


if __name__ == '__main__':
    unittest.main()
