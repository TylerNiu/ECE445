"""Cyclic raw counts must not create a full-turn jump near joint HOME."""
import math
import unittest

from lamp_kinematics.model import Arm


class EncoderAngleTests(unittest.TestCase):
    def test_id2_readout_crosses_raw_zero_continuously(self):
        arm = Arm.load()
        raws, angles, positions = [], [], []
        for count in (3, 2, 1, 0, 4095, 4094, 4093):
            raw = list(arm.home); raw[1] = count
            q = arm.raw_to_angles(raw, enforce_limits=False)
            raws.append(raw); angles.append(q[1]); positions.append(arm.forward(q)['position_mm'])
        step = -arm.signs[1]*360/arm.counts
        for a, b in zip(angles, angles[1:]):
            self.assertAlmostEqual(b-a, step)
        self.assertTrue(all(math.dist(a, b) < 1 for a, b in zip(positions, positions[1:])))
        self.assertLess(max(angles)-min(angles), 1)

    def test_same_rotation_on_each_side_of_raw_wrap_has_the_same_home_relative_branch(self):
        arm = Arm.load()
        for i in range(4):
            before = list(arm.home); before[i] = 0
            after = list(arm.home); after[i] = 4095
            qa = arm.raw_to_angles(before, enforce_limits=False)
            qb = arm.raw_to_angles(after, enforce_limits=False)
            self.assertAlmostEqual(qb[i]-qa[i], -arm.signs[i]*360/arm.counts)

    def test_home_stays_zero_and_out_of_range_is_still_blocked_for_commands(self):
        arm = Arm.load()
        self.assertEqual(arm.raw_to_angles(arm.home), (0, 0, 0, 0))
        raw = list(arm.home); raw[1] = 4095
        with self.assertRaisesRegex(ValueError, 'ACTIVE saved limits'):
            arm.raw_to_angles(raw)
        q = arm.raw_to_angles(raw, enforce_limits=False)
        self.assertGreater(q[1], 0)
        with self.assertRaises(ValueError):
            arm.angles_to_raw(q)
