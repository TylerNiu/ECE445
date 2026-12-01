"""Protocol tests with synthetic bytes; never open a real COM port."""
import unittest
from unittest.mock import patch

from lamp_kinematics.servo_bus import ServoBus, ServoFault


def reply(ident, data=(), error=0):
    body = bytes((ident, len(data)+2, error, *data))
    return b"\xff\xff" + body + bytes(((~sum(body)) & 255,))


class Wire:
    def __init__(self, response):
        self.response = response
        self.pending = b""
        self.packet = None

    def reset_input_buffer(self):
        self.pending = b""

    def write(self, packet):
        self.packet = packet
        self.pending = self.response
        return len(packet)

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, count):
        data, self.pending = self.pending[:1], self.pending[1:]  # fragmented reply
        return data


class ServoBusTests(unittest.TestCase):
    def bus(self, response):
        bus = ServoBus.__new__(ServoBus)
        bus.serial = Wire(response)
        return bus

    def test_goal_packet_only_writes_goal_position(self):
        bus = self.bus(reply(3))
        bus.goal(3, 2040)
        self.assertEqual(bus.serial.packet[:8], bytes((255, 255, 3, 5, 3, 42, 248, 7)))
        self.assertEqual(sum(bus.serial.packet[2:]) & 255, 255)

    def test_position_initializes_requested_speed_and_retains_gentle_acceleration(self):
        bus = self.bus(reply(3))
        bus.position(3, 2040, speed=80)
        self.assertEqual(bus.serial.packet[5:-1], bytes((41, 1, 248, 7, 0, 0, 80, 0)))
        self.assertEqual(sum(bus.serial.packet[2:]) & 255, 255)
        bus.position(3, 2040)
        self.assertEqual(bus.serial.packet[-3:-1], bytes((10, 0)))

    def test_zero_or_excessive_servo_speed_never_reaches_bus(self):
        for speed in (0, -1, 684, 1.5):
            bus = self.bus(reply(3))
            with self.assertRaises(ValueError):
                bus.position(3, 2040, speed=speed)
            self.assertIsNone(bus.serial.packet)

    def test_position_encodes_selected_acceleration(self):
        bus = self.bus(reply(3))
        bus.position(3, 2040, speed=683, acceleration=4)
        self.assertEqual(bus.serial.packet[5:-1], bytes((41, 4, 248, 7, 0, 0, 171, 2)))
        for acceleration in (0, 11, 2.5):
            with self.assertRaises(ValueError):
                bus.position(3, 2040, acceleration=acceleration)

    def test_higher_speed_is_encoded_without_the_old_160_count_clamp(self):
        bus = self.bus(reply(3))
        bus.position(3, 2040, speed=683)
        self.assertEqual(bus.serial.packet[-3:-1], bytes((171, 2)))

    def test_fragmented_reply_and_leading_noise(self):
        bus = self.bus(b"noise" + reply(2, (94, 3)))
        self.assertEqual(bus.read(2, 56, 2), bytes((94, 3)))

    def test_load_sign_magnitude_is_decoded_as_magnitude(self):
        # Position 862, speed zero, load -40, 12.2V and 35C.
        bus = self.bus(reply(2, (94, 3, 0, 0, 40, 4, 122, 35)))
        self.assertEqual(bus.feedback(2), {"raw": 862, "load": 40, "voltage": 12.2, "temperature": 35})

    def test_status_error_preserves_id_and_inhibits_followup_writes(self):
        bus = self.bus(reply(3, error=32))
        with self.assertRaises(ServoFault) as captured:
            bus.read(3, 56, 2)
        self.assertEqual(captured.exception.ident, 3)
        self.assertEqual(captured.exception.error_code, 32)
        self.assertTrue(captured.exception.inhibit_writes)

    def test_bad_checksum_times_out(self):
        bus = self.bus(reply(2, (0, 0))[:-1] + b"\x00")
        with patch("lamp_kinematics.servo_bus.time.monotonic", side_effect=[n*.01 for n in range(30)]):
            with self.assertRaises(ServoFault):
                bus.read(2, 56, 2)
