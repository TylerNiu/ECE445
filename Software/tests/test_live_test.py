"""Safety-path checks using a fake bus; no serial connections."""
import threading
from dataclasses import replace
import unittest

from lamp_kinematics import Arm
from lamp_kinematics.live_test import StallWatch, checked_feedback, execute, hold_healthy, plan_test
from lamp_kinematics.servo_bus import ServoFault


class FakeBus:
    def __init__(self):
        self.raw = (2964, 852, 2067, 1268)
        self.commands = []
        self.bad = None
        self.load = 0
        self.temp = 35

    def feedback(self, ident):
        if ident == self.bad:
            raise ServoFault("overload flag")
        return {"raw": self.raw[ident-1], "temperature": self.temp,
                "load": self.load, "voltage": 12.2}

    def position(self, ident, raw):
        self.commands.append((ident, raw))


class LiveTestChecks(unittest.TestCase):
    def setUp(self):
        self.arm = replace(Arm.load(), home=(2967, 862, 2096, 1326),
                           low=(1975, 93, 1236, 1006), high=(3909, 1685, 2942, 2257),
                           home_angles=(0, 0, 0, 0), geometry_offsets=(0, 0, 0, 0), signs=(1, -1, 1, 1))
        self.bus = FakeBus()

    def test_stop_before_start_emits_no_commands(self):
        stop = threading.Event()
        stop.set()
        execute(self.bus, self.arm, {}, stop, lambda s: None)
        self.assertEqual(self.bus.commands, [])

    def test_preview_uses_actual_pose_and_limits_change(self):
        plan = plan_test(self.arm, self.bus.raw, 0.2)
        old_q = self.arm.raw_to_angles(self.bus.raw)
        self.assertLessEqual(max(abs(a-b) for a, b in zip(plan["angles_deg"], old_q)), 3)
        self.assertEqual(self.bus.commands, [])

    def test_changed_pose_blocks_start_before_any_write(self):
        plan = plan_test(self.arm, self.bus.raw, 0.2)
        self.bus.raw = (2970, 852, 2067, 1268)
        with self.assertRaises(ServoFault):
            execute(self.bus, self.arm, plan, threading.Event(), lambda s: None)
        self.assertEqual(self.bus.commands, [])

    def test_load_temperature_and_servo_fault_block_start(self):
        for setting, value in (("load", 600), ("temp", 55), ("bad", 3)):
            bus = FakeBus()
            setattr(bus, setting, value)
            with self.assertRaises(ServoFault):
                checked_feedback(bus, self.arm)
            self.assertEqual(bus.commands, [])

    def test_faulted_servo_goal_is_not_rewritten_during_hold(self):
        self.bus.bad = 3
        result = hold_healthy(self.bus, self.arm)
        self.assertIn("ID3 HOLD UNCONFIRMED", result)
        self.assertEqual([i for i, r in self.bus.commands], [1, 2, 4])

    def test_invalid_test_distances_rejected(self):
        for value in (0, -1, 2, float("nan")):
            with self.assertRaises(ValueError):
                plan_test(self.arm, self.bus.raw, value)

    def test_stall_timer_excludes_slow_ramp_before_meaningful_error(self):
        watch = StallWatch([2075])
        watch.update(0, 2075, 2075, 0)
        watch.update(0, 2075, 2073, 5)
        watch.update(0, 2075, 2071, 10)  # error exceeds shared tolerance only now
        watch.update(0, 2075, 2071, 10.9)
        with self.assertRaises(ServoFault):
            watch.update(0, 2075, 2071, 11.1)

    def test_stall_watch_resets_when_joint_moves_or_error_clears(self):
        watch = StallWatch([2075])
        watch.update(0, 2075, 2071, 0)
        watch.update(0, 2073, 2069, 0.8)
        watch.update(0, 2073, 2069, 1.6)
        watch.update(0, 2073, 2073, 1.7)
        watch.update(0, 2073, 2069, 5)
        watch.update(0, 2073, 2069, 5.9)
        with self.assertRaises(ServoFault):
            watch.update(0, 2073, 2069, 6.1)

    def test_single_count_jitter_does_not_mask_stall(self):
        watch = StallWatch([2075])
        watch.update(0, 2075, 2065, 0)
        watch.update(0, 2074, 2065, 0.5)
        watch.update(0, 2075, 2065, 0.9)
        with self.assertRaises(ServoFault):
            watch.update(0, 2074, 2065, 1.1)

    def test_three_count_final_residual_is_not_a_stall(self):
        watch = StallWatch([1291])
        for now in (0, .5, 1, 10):
            watch.update(0, 1291, 1294, now)

    def test_latched_fault_is_not_cleared_by_a_later_clean_read(self):
        result = hold_healthy(self.bus, self.arm, skip_ids={3})
        self.assertIn("ID3 HOLD UNCONFIRMED", result)
        self.assertEqual([i for i, r in self.bus.commands], [1, 2, 4])


if __name__ == "__main__":
    unittest.main()
