import json
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

from lamp_kinematics.model import Arm
from lamp_kinematics.joint_limits import angle_limits, propose_limits, raw_intervals, save_limits
from lamp_kinematics.direct_motion import HealthMonitor, check_command_envelope, execute_direct
from lamp_kinematics.finger_tracking import pose_at
from lamp_kinematics.planning import plan_table, table_observation
from lamp_kinematics.safety import SafetyModel
from lamp_kinematics.servo_bus import ServoFault


class WrappedConstraintsTests(unittest.TestCase):
    def setUp(self):
        self.original = Arm.load()
        home = list(self.original.home); home[1] = 872
        historical = replace(self.original, home=tuple(home))
        self.arm = propose_limits(historical, [-90]*4, [90]*4)
        self.safety = SafetyModel(self.arm)

    def raw(self, angle):
        return self.arm.angles_to_raw((0, angle, 0, 0))

    def test_save_joint_range_that_straddles_raw_zero_and_reload(self):
        self.assertLess(self.arm.low[1], 0)
        self.assertEqual(len(raw_intervals(self.arm, 1)), 2)
        lo, hi = angle_limits(self.arm)
        self.assertAlmostEqual(lo[1], -90)
        self.assertAlmostEqual(hi[1], 90)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'arm.json'
            path.write_text(Path('config/arm.json').read_text())
            saved, info = save_limits(self.original, [-90]*4, [90]*4, path)
            self.assertEqual(Arm.load(path), saved)
            self.assertTrue(Path(info['backup']).exists())
            self.assertEqual(json.loads(path.read_text())['joint_limit_coordinates'], 'continuous_raw_centered_on_home')

    def test_read_write_angles_and_safety_stay_continuous_through_zero(self):
        for angle in (-90, 0, 70, 76.5, 76.7, 80, 90):
            raw = self.raw(angle)
            self.assertAlmostEqual(self.arm.raw_to_angles(raw)[1], angle, delta=.045)
            self.safety.check_raw(raw)
        self.safety.validate_raw_transition(self.raw(70), self.raw(70), self.raw(80))
        check_command_envelope(self.raw(70), self.raw(80), self.raw(75), arm=self.arm)
        with self.assertRaises(ServoFault):
            check_command_envelope(self.raw(70), self.raw(80), self.raw(68), arm=self.arm)

    def test_ik_recovers_wrapped_target_and_ranks_short_joint_travel(self):
        end = self.arm.angles_to_raw((0, 80, 10, 20))
        start = self.arm.angles_to_raw((0, 70, 10, 20))
        observed = table_observation(self.arm, end)
        plan = plan_table(self.arm, self.safety, start, observed['table_hit_mm'][:2],
                          observed['elevation_deg'], observed['azimuth_deg'], observed['position_mm'][2], independent=True)
        self.assertEqual(plan['end'], end)
        self.assertLess(plan['total_motor_travel_deg'], 11)

    def test_frame_pose_interpolation_does_not_interpolate_through_half_turn(self):
        a, b = list(self.arm.home), list(self.arm.home)
        a[1], b[1] = 2, 4094
        middle = pose_at([(10, a), (10.2, b)], 10.1)
        self.assertAlmostEqual(middle[1], 0)
        self.assertAlmostEqual(self.arm.raw_to_angles(middle)[1], self.arm.raw_to_angles([*a[:1], 0, *a[2:]])[1])

    def test_unverified_firmware_boundary_move_never_writes_motor_commands(self):
        bus = Mock()
        start, end = self.raw(70), self.raw(80)
        bus.feedback.side_effect = lambda i: dict(raw=start[i-1], voltage=12.2, load=0, temperature=30)
        bus.read.return_value = b'\x00'
        stop = Mock(); stop.is_set.return_value = False
        with self.assertRaisesRegex(ServoFault, 'firmware boundary'):
            execute_direct(bus, self.arm, {'start': start, 'end': end}, stop, lambda *a: None,
                           lambda *a: None, self.safety, HealthMonitor())
        bus.position.assert_not_called()
        bus.write.assert_not_called()
