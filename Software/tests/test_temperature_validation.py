"""Corroborate a single hot sample without masking heat, load, or bus faults."""
import unittest

from lamp_kinematics import Arm
from lamp_kinematics.motion import checked_feedback
from lamp_kinematics.servo_bus import ServoFault


class TemperatureBus:
    def __init__(self, temperatures=(82, 36, 36, 36), direct=(36, 36, 36), load_at=None,
                 fault_at=None):
        self.arm = Arm.load()
        self.temperatures = list(temperatures)
        self.direct = list(direct)
        self.samples = 0
        self.direct_reads = 0
        self.load_at = load_at
        self.fault_at = fault_at

    def feedback(self, ident):
        f = dict(raw=self.arm.home[ident-1], temperature=36, load=40, voltage=12.2)
        if ident == 3:
            self.samples += 1
            if self.samples == self.fault_at:
                raise ServoFault("ID3: servo error 0x20", 3, 0x20)
            f["temperature"] = self.temperatures.pop(0)
            if self.samples == self.load_at:
                f["load"] = 700
        return f

    def read(self, ident, address, count):
        assert (ident, address, count) == (3, 63, 1)
        self.direct_reads += 1
        result = self.direct.pop(0)
        if isinstance(result, Exception):
            raise result
        return bytes((result,))

    def write(self, *args):
        raise AssertionError("Health validation must not write any servo register")

    position = goal = write


class TemperatureValidationTests(unittest.TestCase):
    def test_observed_82_to_36_spike_requires_all_six_cool_confirmations(self):
        bus = TemperatureBus()
        reports = []
        f = checked_feedback(bus, bus.arm, reports.append)
        self.assertEqual(f[2]["temperature"], 36)
        self.assertEqual(bus.samples, 4)
        self.assertEqual(bus.direct_reads, 3)
        self.assertTrue(any("82 C" in report for report in reports))

    def test_sustained_heat_stops_at_unchanged_threshold(self):
        bus = TemperatureBus(temperatures=(55, 55))
        with self.assertRaises(ServoFault) as raised:
            checked_feedback(bus, bus.arm)
        self.assertTrue(raised.exception.inhibit_writes)
        self.assertEqual(raised.exception.feedback["temperature"], 55)

    def test_even_last_hot_confirmation_is_not_filtered(self):
        bus = TemperatureBus(temperatures=(82, 36, 36, 60))
        with self.assertRaisesRegex(ServoFault, "temperature=60"):
            checked_feedback(bus, bus.arm)

    def test_independent_temperature_register_can_also_stop_motion(self):
        bus = TemperatureBus(direct=(36, 63))
        with self.assertRaisesRegex(ServoFault, "temperature=63"):
            checked_feedback(bus, bus.arm)

    def test_load_alarm_is_immediate_in_initial_or_confirmation_packet(self):
        for sample in (1, 2):
            with self.subTest(sample=sample):
                bus = TemperatureBus(load_at=sample)
                with self.assertRaisesRegex(ServoFault, "load=700"):
                    checked_feedback(bus, bus.arm)
                self.assertEqual(bus.direct_reads, 0)

    def test_servo_error_flag_during_corroboration_is_never_filtered(self):
        bus = TemperatureBus(fault_at=2)
        with self.assertRaises(ServoFault) as raised:
            checked_feedback(bus, bus.arm)
        self.assertEqual(raised.exception.error_code, 0x20)

    def test_communication_failure_during_corroboration_still_stops(self):
        bus = TemperatureBus(direct=(ServoFault("ID3: response timeout", 3),))
        with self.assertRaisesRegex(ServoFault, "timeout"):
            checked_feedback(bus, bus.arm)


if __name__ == "__main__":
    unittest.main()
