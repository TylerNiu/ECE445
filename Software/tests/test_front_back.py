"""Mirror geometry is symmetric; configured joint limits need not be."""
from dataclasses import replace
import math
import unittest

from lamp_kinematics.model import Arm
from lamp_kinematics.planning import plan_table
from lamp_kinematics.safety import SafetyModel


class FrontBackTests(unittest.TestCase):
    def test_mirrored_pose_needs_opposite_wrist_range_not_a_yaw_flip(self):
        current = Arm.load()
        # Freeze the physical angle intervals for this recorded diagnosis,
        # independently of later operator HOME/range calibration.
        arm = replace(current, home_angles=(0, 90, 0, 0), geometry_offsets=(0, 0, 0, 0),
                      low=tuple(h+d for h, d in zip(current.home, (-989, -757, -821, -285))),
                      high=tuple(h+d for h, d in zip(current.home, (945, 835, 885, 966))))
        back = plan_table(arm, SafetyModel(arm), arm.home, (-200, 0), 80.2, 180, 196, independent=True)
        yaw, shoulder, elbow, wrist = back['angles_deg']
        mirror = (yaw, 180-shoulder, -elbow, -wrist)
        pb = arm.forward(back['angles_deg']); pf = arm.forward(mirror)
        self.assertAlmostEqual(pb['position_mm'][0], -pf['position_mm'][0])
        self.assertAlmostEqual(pb['position_mm'][2], pf['position_mm'][2])
        self.assertLess(mirror[3], -80)
        with self.assertRaises(ValueError):
            arm.angles_to_raw(mirror)
        # Diagnostic model only: a symmetric wrist allows the exact mirrored
        # pose at base yaw zero and front beam azimuth zero. Real limits stay put.
        low = list(arm.low); low[3] = arm.home[3]-round(85*arm.counts/360)
        symmetric = replace(arm, low=tuple(low))
        front = plan_table(symmetric, SafetyModel(symmetric), symmetric.home,
                           (200, 0), 80.2, 0, 196, independent=True)
        self.assertAlmostEqual(front['base_yaw_deg'], 0)
        self.assertAlmostEqual(front['beam_azimuth_deg'], 0)
        self.assertLess(front['rounded_spot_error_mm'], .5)
