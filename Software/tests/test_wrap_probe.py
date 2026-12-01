import math
from dataclasses import replace
import unittest
from unittest.mock import patch
import tempfile
from pathlib import Path

from lamp_kinematics.model import Arm
from lamp_kinematics.joint_limits import propose_limits
from lamp_kinematics.safety import SafetyModel
from lamp_kinematics.direct_motion import HealthMonitor
from lamp_kinematics.wrap_probe import preview_probe, run_probe


class ProbePlant:
    def __init__(self, arm, long_way=False, stop_at=None):
        self.positions = list(map(float, arm.home)); self.positions[1] = 4.
        self.goals = list(map(round, self.positions))
        self.torque = [1, 0, 1, 1]
        self.time, self.stopped, self.writes = 0., False, []
        self.long_way, self.stop_at = long_way, stop_at
    def feedback(self, ident):
        return dict(raw=round(self.positions[ident-1]) % 4096, load=40, voltage=12.2, temperature=34)
    def read(self, ident, address, count):
        if address == 33: return b'\x00'
        if address == 9: return bytes((0, 0, 255, 15))
        if address == 18: return bytes((12,))
        if address == 40: return bytes((self.torque[ident-1],))
        if address == 42: return self.goals[ident-1].to_bytes(2, 'little')
        raise AssertionError(address)
    def position(self, ident, raw, speed=10):
        self.writes.append((ident, 'goal', raw, speed)); self.goals[ident-1] = raw
    def write(self, ident, address, values):
        self.writes.append((ident, address, tuple(values)))
        assert address == 40
        self.torque[ident-1] = values[0]
    def is_set(self): return self.stopped
    def set(self): self.stopped = True
    def wait(self, seconds):
        self.time += seconds
        if self.stop_at is not None and self.time >= self.stop_at: self.set()
        if self.torque[1]:
            current = self.positions[1] % 4096
            delta = self.goals[1]-current
            if not self.long_way: delta = (delta+2048) % 4096-2048
            if abs(delta) > 1e-6:
                self.positions[1] += math.copysign(min(abs(delta), 10*seconds), delta)


class WrapProbeTests(unittest.TestCase):
    def setUp(self):
        # Offline plant simulations do not override the real operator's lockout.
        self.permission = patch('lamp_kinematics.wrap_probe.ensure_probe_allowed')
        self.permission.start(); self.addCleanup(self.permission.stop)
        current = Arm.load(); home = list(current.home); home[1] = 872
        self.arm = propose_limits(replace(current, home=tuple(home)), [-90]*4, [90]*4)
        self.safety = SafetyModel(self.arm)
    def run_plant(self, plant):
        start = tuple(plant.feedback(i)['raw'] for i in range(1, 5))
        plan = preview_probe(self.arm, self.safety, start)
        with patch('lamp_kinematics.wrap_probe.time.monotonic', lambda: plant.time):
            return run_probe(plant, self.arm, self.safety, HealthMonitor(), plan, plant, lambda *a: None, lambda *a: None)
    def test_short_route_is_observed_and_other_joints_never_commanded(self):
        plant = ProbePlant(self.arm)
        result = self.run_plant(plant)
        self.assertEqual(result['status'], 'short_path_confirmed')
        self.assertTrue(any(row['raw'][1] > 4080 for row in result['trace']))
        self.assertTrue(all(w[0] == 2 for w in plant.writes))
        self.assertEqual(plant.goals[1], plant.feedback(2)['raw'])
    def test_long_way_stops_after_only_three_counts_away_and_holds(self):
        plant = ProbePlant(self.arm, long_way=True)
        result = self.run_plant(plant)
        self.assertEqual(result['status'], 'wrong_direction')
        self.assertLessEqual(plant.positions[1]-4, 3)
        self.assertTrue(all(w[0] == 2 for w in plant.writes))
        self.assertEqual(plant.goals[1], plant.feedback(2)['raw'])
    def test_stop_interrupts_and_holds_selected_joint(self):
        plant = ProbePlant(self.arm, stop_at=.2)
        result = self.run_plant(plant)
        self.assertEqual(result['status'], 'stopped')
        self.assertEqual(plant.goals[1], plant.feedback(2)['raw'])
    def test_small_static_holding_offset_on_another_joint_does_not_block_probe(self):
        plant = ProbePlant(self.arm)
        plant.positions[2] -= 4  # Goal retained; normal stationary residual.
        result = self.run_plant(plant)
        self.assertEqual(result['status'], 'short_path_confirmed')
        self.assertTrue(all(w[0] == 2 for w in plant.writes))
    def test_home_position_is_not_used_as_a_large_approach_move(self):
        with self.assertRaisesRegex(ValueError, 'manually position'):
            preview_probe(self.arm, self.safety, self.arm.home)
    def test_operator_report_blocks_further_hardware_tests(self):
        from lamp_kinematics.servo_routes import probe_block_reason
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'route.json'
            path.write_text('{"further_probe_enabled": false}')
            self.assertIn('disabled', probe_block_reason(path))
