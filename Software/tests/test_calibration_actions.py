"""Manual-calibration polling must never silently enable or release a motor."""
import unittest

from lamp_kinematics import Arm
from lamp_kinematics.calibration_actions import free_joint, hold_joint, read_joint
from lamp_kinematics.servo_bus import ServoFault


class CalibrationBus:
    def __init__(self):
        self.commands = []
        self.torque = 0
        self.raw = 2075
        self.temperature = 35

    def read(self, ident, address, count):
        return bytes((self.torque,)) if address == 40 else b"\x00"

    def feedback(self, ident):
        return {"raw": self.raw, "load": 0, "voltage": 12.2, "temperature": self.temperature}

    def position(self, ident, raw):
        self.commands.append(("goal", ident, raw))

    def write(self, ident, address, values):
        self.commands.append(("torque", ident, values[0]))
        self.torque = values[0]


class CalibrationActionsTests(unittest.TestCase):
    def test_polling_preserves_both_free_and_holding_states(self):
        bus = CalibrationBus()
        for torque in (0, 1):
            bus.torque = torque
            self.assertEqual(read_joint(bus, 3)["torque"], torque)
        self.assertEqual(bus.commands, [])

    def test_hold_sets_actual_position_before_torque(self):
        bus = CalibrationBus()
        hold_joint(bus, Arm.load(), 3)
        self.assertEqual(bus.commands, [("goal", 3, 2075), ("torque", 3, 1)])

    def test_free_only_writes_torque_off(self):
        bus = CalibrationBus()
        bus.torque = 1
        free_joint(bus, 3)
        self.assertEqual(bus.commands, [("torque", 3, 0)])

    def test_hold_refuses_out_of_range_or_hot_without_writes(self):
        for raw, temperature in (((Arm.load().low[2]-1) % 4096, 35), (2075, 60)):
            bus = CalibrationBus()
            bus.raw, bus.temperature = raw, temperature
            with self.assertRaises(ServoFault):
                hold_joint(bus, Arm.load(), 3)
            self.assertEqual(bus.commands, [])

    def test_manual_visualization_accepts_valid_raw_outside_motion_limits(self):
        arm = Arm.load()
        raw = (2967, arm.home[1], (arm.low[2]-1) % 4096, 1326)
        with self.assertRaises(ValueError):
            arm.raw_to_angles(raw)
        angles = arm.raw_to_angles(raw, enforce_limits=False)
        self.assertGreater(abs(angles[2]), 75)
        with self.assertRaises(ValueError):
            arm.raw_to_angles((2967, 862, 65535, 1326), enforce_limits=False)
