from pathlib import Path
import json
import math
import threading
import unittest
from unittest.mock import Mock

from raspberry_pi.standalone_lamp import Link, camera_ray, frame_controls, frame_pose, packet


class StandaloneBridgeTests(unittest.TestCase):
    def test_realign_sends_no_second_write_request_while_the_first_is_pending(self):
        link = Link.__new__(Link)
        link.home_set = link.home_recovered = False
        link.send = Mock()
        reads = iter((None, None, 'ready'))

        def read():
            link.home_set = next(reads) == 'ready'

        link.read = read
        stop = Mock(spec=threading.Event)
        stop.is_set.return_value = False
        link.capture_home(stop, realign=True)
        link.send.assert_called_once_with('REALIGN_HOME')

    def test_transport_crc_matches_firmware_fixture(self):
        self.assertEqual(packet('123456789'), b'123456789*29B1\n')

    def test_calibrated_ray_at_image_center_is_forward_and_normalized(self):
        fit = json.loads((Path(__file__).resolve().parents[1]/'config/camera-ray-fit.json').read_text())
        ray = camera_ray(fit, [(size-1)/2 for size in fit['image_size']])
        self.assertAlmostEqual(math.hypot(*ray), 1.)
        self.assertGreater(ray[0], .9)
        with self.assertRaises(ValueError):
            camera_ray(fit, (-10, 0))

    def test_capture_pose_interpolates_and_rejects_stale_feedback(self):
        samples = [(1., (1000, 1100, 1200, 1300)), (1.1, (1020, 1100, 1220, 1300))]
        self.assertEqual(frame_pose(samples, 1.05), [1010, 1100, 1210, 1300])
        self.assertIsNone(frame_pose(samples, 1.4))

    def test_brightness_and_fingertip_share_a_frame(self):
        fit = json.loads((Path(__file__).resolve().parents[1]/'config/camera-ray-fit.json').read_text())
        tip = {'state': 'found', 'source': 'landmark', 'pixel': [320, 240],
               'index_pixel': [210, 180]}
        pose = (2066, 2086, 2077, 1343)
        for name, code in (('open_palm', 3), ('closed_fist', 4)):
            tip['gesture'] = name
            self.assertEqual(frame_controls(fit, tip, pose),
                             (code, camera_ray(fit, tip['index_pixel']), pose))
            self.assertEqual(frame_controls(fit, tip, None), (code, (0., 0., 0.), (0, 0, 0, 0)))
        tip['index_pixel'] = None
        self.assertEqual(frame_controls(fit, tip, pose), (4, (0., 0., 0.), (0, 0, 0, 0)))
