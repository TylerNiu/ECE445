from dataclasses import replace
import json
from pathlib import Path
import tempfile
import time
import tkinter as tk
import unittest

from lamp_kinematics.model import Arm
from lamp_kinematics.joint_limits import angle_limits, propose_limits, save_limits
from lamp_kinematics.limits_view import LimitsWindow


class JointLimitsTests(unittest.TestCase):
    def setUp(self): self.arm = Arm.load()

    def test_existing_bounds_round_trip_without_encoder_sign_errors(self):
        minimum, maximum = angle_limits(self.arm)
        result = propose_limits(self.arm, minimum, maximum)
        self.assertEqual(result.low, self.arm.low)
        self.assertEqual(result.high, self.arm.high)
        minimum, maximum = list(minimum), list(maximum)
        minimum[3] = min(minimum[3]-5, -85)
        result = propose_limits(self.arm, minimum, maximum)
        self.assertLess(result.low[3], self.arm.low[3])
        self.assertEqual(result.home, self.arm.home)
        self.assertEqual(result.signs, self.arm.signs)

    def test_bad_values_home_exclusion_and_wrap_are_rejected(self):
        low, high = map(list, angle_limits(self.arm))
        for index, value in ((3, float('nan')), (3, 5), (0, -1000)):
            edited = list(low); edited[index] = value
            with self.assertRaises(ValueError): propose_limits(self.arm, edited, high)

    def test_save_backs_up_exact_original_and_preserves_home_and_other_configuration(self):
        original = Path('config/arm.json').read_text()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'arm.json'; path.write_text(original)
            low, high = map(list, angle_limits(self.arm)); low[3] = min(low[3]-5, -85)
            result, info = save_limits(self.arm, low, high, path)
            self.assertEqual(Path(info['backup']).read_text(), original)
            self.assertEqual(Arm.load(path), result)
            self.assertEqual(Arm.load(path).home, self.arm.home)
            data = json.loads(path.read_text()); before = json.loads(original)
            self.assertEqual(data['lengths_mm'], before['lengths_mm'])
            self.assertEqual(data['joint_raw_sign'], before['joint_raw_sign'])
            old = path.read_bytes()
            with self.assertRaises(ValueError): save_limits(self.arm, low, high, path)
            self.assertEqual(path.read_bytes(), old)

    def test_gui_capture_and_save_only_request_read_and_configuration_actions(self):
        root = tk.Tk(); root.withdraw()
        requests = []
        try:
            window = LimitsWindow(root, self.arm, lambda a, d: requests.append((a, d)) or True,
                                  lambda: self.fail('Unexpected stop'), lambda *a: self.fail('Unexpected torque write'))
            rows = [{'raw': r, 'torque': 0} for r in self.arm.home]
            rows[3]['raw'] = self.arm.home[3]-900
            window.update_motors(rows)
            window.capture(3, 'min')
            self.assertEqual(requests[-1], ('limits_capture', {'index': 3, 'edge': 'min'}))
            window.receive('limits_captured', {'index': 3, 'edge': 'min', 'angle': -79.1015625})
            window.save()
            self.assertEqual(requests[-1][0], 'limits_save')
            self.assertAlmostEqual(requests[-1][1]['minimum'][3], -79.1015625)
            window.last_feedback = 0
            window.capture(0, 'max')
            self.assertEqual(len(requests), 2)
        finally: root.destroy()
