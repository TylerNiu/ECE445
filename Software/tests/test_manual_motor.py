"""Direct manual targets are sent in full, with safety and health checks."""
import threading
import unittest

from lamp_kinematics import Arm
from lamp_kinematics.manual_motor import send_target
from lamp_kinematics.safety import SafetyModel
from lamp_kinematics.servo_bus import ServoFault


class Bus:
    def __init__(self):
        self.arm = Arm.load()
        self.raw = (3134, 308, 1944, 2183)
        self.writes = []
        self.load = 40

    def feedback(self, ident):
        return dict(raw=self.raw[ident-1], load=self.load, voltage=12.2, temperature=35)

    def read(self, ident, address, count):
        if address == 40:
            return b'\x01'
        if address == 42:
            return self.raw[ident-1].to_bytes(2, 'little')
        raise AssertionError((address, count))

    def position(self, ident, raw, speed=10, *, acceleration=1):
        self.writes.append((ident, raw, speed))


class ManualMotorTests(unittest.TestCase):
    def test_full_requested_angle_is_sent_without_twelve_count_cap(self):
        bus = Bus()
        q = bus.arm.raw_to_angles(bus.raw)
        angle = q[1]-5
        result = send_target(bus, bus.arm, SafetyModel.load(bus.arm), 2, angle, 5, threading.Event())
        self.assertEqual(len(bus.writes), 1)
        self.assertEqual(bus.writes[0][0], 2)
        self.assertGreater(abs(bus.writes[0][1]-bus.raw[1]), 12)
        self.assertAlmostEqual(result['target_angle_deg'], angle)
        self.assertEqual(bus.writes[0][2], 57)

    def test_stop_and_load_alarm_prevent_target_write(self):
        for stopped, load in ((True, 40), (False, 700)):
            bus = Bus()
            bus.load = load
            stop = threading.Event()
            if stopped:
                stop.set()
                send_target(bus, bus.arm, SafetyModel.load(bus.arm), 2, 130, 5, stop)
            else:
                with self.assertRaises(ServoFault):
                    send_target(bus, bus.arm, SafetyModel.load(bus.arm), 2, 130, 5, stop)
            self.assertEqual(bus.writes, [])

    def test_out_of_range_angle_and_speed_do_not_write(self):
        for angle, speed in ((999, 5), (130, 0), (130, 61)):
            bus = Bus()
            with self.assertRaises(ValueError):
                send_target(bus, bus.arm, SafetyModel.load(bus.arm), 2, angle, speed, threading.Event())
            self.assertEqual(bus.writes, [])

    def test_manual_target_accepts_45_degree_speed(self):
        bus = Bus()
        angle = bus.arm.raw_to_angles(bus.raw)[1]-5
        result = send_target(bus, bus.arm, SafetyModel.load(bus.arm), 2, angle, 45, threading.Event())
        self.assertEqual(bus.writes[0][2], 512)
        self.assertEqual(result['speed_deg_s'], 45)


if __name__ == '__main__':
    unittest.main()
