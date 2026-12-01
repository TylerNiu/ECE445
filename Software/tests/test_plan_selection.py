"""The first feasible source height must not override minimum joint travel."""
import math
import unittest
from unittest.mock import Mock, patch

from lamp_kinematics.planning import plan_table


class PlanSelectionTests(unittest.TestCase):
    def test_rank_across_heights_before_selecting_a_safe_branch(self):
        class Arm:
            counts = 360
            poses = {}
            def raw_to_angles(self, raw, enforce_limits=True): return tuple(raw)
            def continuous_raw(self, raw): return tuple(raw)
            def inverse(self, source, pitch, seed, yaw_deg=None):
                raw = (100 if source[2] == 100 else 5, 0, 0, 0)
                self.poses[raw] = source
                return [{'raw_preview': raw, 'travel_cost': raw[0]**2}]
            def forward(self, angles):
                return dict(position_mm=self.poses[tuple(angles)], direction=(math.sqrt(.5), 0, -math.sqrt(.5)),
                            yaw_deg=0, pitch_deg=-45)
        safety = Mock(table_z=0)
        safety.validate_path.return_value = 1
        with patch('lamp_kinematics.planning._height_choices', return_value=[100, 200]):
            plan = plan_table(Arm(), safety, (0, 0, 0, 0), (300, 0), 45, 0)
        self.assertEqual(plan['height_mm'], 200)
        self.assertEqual(plan['total_motor_travel_deg'], 5)
        self.assertEqual(plan['end'], (5, 0, 0, 0))
