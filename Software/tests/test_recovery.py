"""HOME never bypasses live health or geometric checks; recheck never writes."""
import unittest
from unittest.mock import Mock

from lamp_kinematics.model import Arm
from lamp_kinematics.safety import SafetyModel
from lamp_kinematics.direct_motion import HealthMonitor
from lamp_kinematics.recovery import home_plan, recheck
from lamp_kinematics.servo_bus import ServoFault


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm.load()
        self.bus = Mock()
        self.raw = list(self.arm.home)
        self.bus.feedback.side_effect = lambda i: dict(raw=self.raw[i-1], temperature=30, load=0, voltage=12.2)
        self.monitor = HealthMonitor()
        self.safety = SafetyModel(self.arm)

    def test_home_goal_is_calibrated_upright_and_planning_does_not_write(self):
        self.raw[1] += 15
        plan = home_plan(self.bus, self.arm, self.safety, self.monitor)
        self.assertEqual(plan['end'], self.arm.home)
        self.assertEqual(plan['start'], tuple(self.raw))
        self.bus.write.assert_not_called()
        self.bus.position.assert_not_called()

    def test_recheck_is_read_only_and_still_refuses_an_active_limit_violation(self):
        self.assertEqual(len(recheck(self.bus, self.arm, self.safety, self.monitor)), 4)
        self.raw[2] = self.arm.low[2]-1
        with self.assertRaises(ValueError):
            recheck(self.bus, self.arm, self.safety, self.monitor)
        with self.assertRaises(ValueError):
            home_plan(self.bus, self.arm, self.safety, self.monitor)
        self.bus.position.assert_not_called()

    def test_home_refuses_collision_or_hardware_fault(self):
        safety = Mock()
        safety.check_raw.side_effect = ValueError('collision')
        with self.assertRaisesRegex(ValueError, 'collision'):
            home_plan(self.bus, self.arm, safety, self.monitor)
        self.bus.feedback.side_effect = ServoFault('overload', 3, 32)
        with self.assertRaisesRegex(ServoFault, 'overload'):
            home_plan(self.bus, self.arm, self.safety, self.monitor)
        self.bus.position.assert_not_called()
