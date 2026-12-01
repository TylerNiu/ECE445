"""User-selected continuous fault delays and direct IK goal behavior."""
import unittest
from unittest.mock import patch

from lamp_kinematics.direct_motion import HealthMonitor, SPEED_RAW, check_command_envelope, execute_direct
from lamp_kinematics.safety import SafetyModel
from lamp_kinematics.servo_bus import ServoFault
from test_motion_execution import Plant


def sample(temperature=35, load=40):
    return dict(raw=2000, temperature=temperature, load=load, voltage=12.2)


class DirectPlant(Plant):
    def read(self, ident, address, length):
        if address == 40:
            return b'\x01'
        if address == 42:
            return int(self.goals[ident-1]).to_bytes(2, 'little')
        return super().read(ident, address, length)


class DirectMotionTests(unittest.TestCase):
    def test_reported_home_runaway_is_rejected_per_joint(self):
        with self.assertRaisesRegex(ServoFault, 'ID2: movement outside'):
            check_command_envelope([2940, 731, 2086, 1268], [2940, 866, 2095, 1287],
                                   [2940, 711, 2092, 1279])
        with self.assertRaisesRegex(ServoFault, 'ID2: movement outside'):
            check_command_envelope([2940, 866, 1285, 2234], [2940, 866, 2095, 1287],
                                   [2940, 845, 1307, 2213])

    def test_wrong_direction_stops_before_large_excursion(self):
        class ReversePlant(DirectPlant):
            def wait(self, seconds):
                old = self.positions[1]
                super().wait(seconds)
                self.positions[1] = old-(self.positions[1]-old)
        plant = ReversePlant()
        with self.assertRaisesRegex(ServoFault, 'ID2: movement outside'):
            self.run_plant(plant)
        self.assertLess(plant.time, .5)
        self.assertEqual(plant.goals, list(map(round, plant.positions)))

    def test_written_goal_must_read_back_before_continuing(self):
        class BadReadback(DirectPlant):
            broken = False
            def position(self, ident, raw, speed=10, *, acceleration=1):
                super().position(ident, raw, speed)
                self.broken = True
            def read(self, ident, address, length):
                if address == 42 and self.broken:
                    return (self.goals[ident-1]+1).to_bytes(2, 'little')
                return super().read(ident, address, length)
        with self.assertRaisesRegex(ServoFault, 'readback'):
            self.run_plant(BadReadback())

    def test_temperature_requires_five_continuous_seconds(self):
        monitor = HealthMonitor()
        for now in (0, 1, 4.99):
            monitor.check(2, sample(temperature=110), now)
        with self.assertRaisesRegex(ServoFault, 'temperature=110'):
            monitor.check(2, sample(temperature=110), 5)

    def test_load_requires_one_point_five_continuous_seconds(self):
        monitor = HealthMonitor()
        for now in (0, .5, 1.49):
            monitor.check(3, sample(load=900), now)
        with self.assertRaisesRegex(ServoFault, 'load=900'):
            monitor.check(3, sample(load=900), 1.5)

    def test_normal_sample_resets_only_its_own_timer(self):
        monitor = HealthMonitor()
        monitor.check(2, sample(temperature=110, load=900), 0)
        monitor.check(2, sample(temperature=35, load=900), 1)
        with self.assertRaisesRegex(ServoFault, 'load=900'):
            monitor.check(2, sample(load=900), 1.5)
        monitor = HealthMonitor()
        monitor.check(2, sample(temperature=110), 0)
        monitor.check(2, sample(), 4)
        monitor.check(2, sample(temperature=110), 5)
        monitor.check(3, sample(temperature=110), 9.9)
        monitor.check(2, sample(temperature=110), 9.99)

    def test_voltage_and_hardware_errors_are_not_delayed(self):
        monitor = HealthMonitor()
        with self.assertRaises(ServoFault):
            monitor.check(1, {**sample(), 'voltage': 8}, 0)
        class FaultBus:
            def feedback(self, ident):
                raise ServoFault('servo overload flag', ident, 32)
        with self.assertRaisesRegex(ServoFault, 'overload flag'):
            monitor.read(FaultBus(), Plant().arm)

    def run_plant(self, plant, speed_raw=SPEED_RAW):
        start = tuple(map(round, plant.positions))
        end = list(start)
        end[1] += 24
        reports = []
        with patch('lamp_kinematics.direct_motion.time.monotonic', plant.monotonic):
            outcome = execute_direct(plant, plant.arm, {'start': start, 'end': tuple(end)},
                                     plant, reports.append, lambda f: None,
                                     SafetyModel(plant.arm), HealthMonitor(), speed_raw=speed_raw)
        return outcome, reports, end

    def test_direct_goal_uses_manual_14_degree_speed_and_retains_holding_goal(self):
        plant = DirectPlant()
        outcome, reports, end = self.run_plant(plant)
        self.assertEqual(outcome['status'], 'completed')
        self.assertEqual(plant.goals, end)
        self.assertTrue(all(speed == SPEED_RAW for _, speed in plant.setup_speeds))
        self.assertTrue(all(abs(a-b) <= 3 for a, b in zip(plant.positions, end)))

    def test_direct_goal_accepts_selected_45_degree_speed(self):
        plant = DirectPlant()
        outcome, _, _ = self.run_plant(plant, speed_raw=512)
        self.assertEqual(outcome['status'], 'completed')
        self.assertTrue(all(speed == 512 for _, speed in plant.setup_speeds))

    def test_stopped_short_is_reported_without_a_stall_fault(self):
        plant = DirectPlant(blocked=True)
        outcome, reports, end = self.run_plant(plant)
        self.assertEqual(outcome['status'], 'settled_offset')
        self.assertNotEqual(outcome['actual_raw'], end)
        self.assertEqual(plant.goals, end)

    def test_stop_still_holds_instead_of_retaining_far_goal(self):
        plant = DirectPlant(stop_at=.1)
        self.run_plant(plant)
        self.assertEqual(plant.goals, list(map(round, plant.positions)))


if __name__ == '__main__':
    unittest.main()
