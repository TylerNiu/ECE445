"""Speed/acceleration bounds, startup stall qualification, and no-op motion."""
import math
import json
import unittest
from unittest.mock import patch

from lamp_kinematics.motion import (ACCELERATION_COUNTS_PER_SECOND2, COUNTS_PER_SECOND,
                                    JointTrajectory, MotionSettings, WORKSPACE_MOTION,
                                    StallWatch, execute)
from lamp_kinematics.servo_bus import ServoFault
from test_motion_execution import Plant


class MotionProfileTests(unittest.TestCase):
    def test_workspace_speed_profile_has_bounded_speed_and_acceleration(self):
        profile = JointTrajectory(421, WORKSPACE_MOTION.speed, WORKSPACE_MOTION.acceleration)
        self.assertLess(profile.duration, JointTrajectory(421).duration/5)
        self.assertAlmostEqual(profile.duration, 421/60+.5)
        dt = .001
        positions = [421*profile.fraction(t*dt) for t in range(math.ceil(profile.duration/dt)+2)]
        speeds = [(b-a)/dt for a, b in zip(positions, positions[1:])]
        acceleration = [(b-a)/dt for a, b in zip(speeds, speeds[1:])]
        self.assertLessEqual(max(speeds), WORKSPACE_MOTION.speed+1e-6)
        self.assertLessEqual(max(map(abs, acceleration)), WORKSPACE_MOTION.acceleration+1e-5)

    def test_motion_settings_reject_unbounded_or_inconsistent_limits(self):
        for options in ({"speed": 0}, {"speed": 121}, {"acceleration": 241},
                        {"servo_speed": 0}, {"servo_speed": 161},
                        {"max_lead": 0}, {"max_lead": 25},
                        {"speed": 60, "servo_speed": 10}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                MotionSettings(**options)

    def test_bounded_single_joint_probe_can_test_breakaway_above_old_lead(self):
        from lamp_kinematics import Arm
        plant = Plant(breakaway=16, startup_friction_only=True)
        plant.arm = Arm.load()
        plant.positions = [3134., 308., 1944., 2168.]
        plant.goals = list(map(round, plant.positions))
        start = tuple(map(round, plant.positions))
        end = list(start)
        end[1] += 24
        reports = []
        settings = MotionSettings(speed=24, acceleration=48, servo_speed=40, max_lead=24)
        with patch("lamp_kinematics.motion.time.monotonic", plant.monotonic):
            outcome = execute(plant, plant.arm, {"start": start, "end": tuple(end)}, plant,
                              reports.append, settings=settings)
        self.assertEqual(outcome["status"], "completed")
        self.assertLessEqual(max(plant.leads), 24)
        self.assertGreater(max(plant.leads), 12)
        self.assertTrue(all(ident == 2 for _, kind, ident, _ in plant.writes if kind == "goal"))
        self.assertLessEqual(abs(plant.positions[1]-end[1]), 3)

    def test_short_and_long_profiles_obey_same_speed_and_acceleration_bounds(self):
        for distance in (.1, 1, 4, 8, 30, 421, 1000):
            profile = JointTrajectory(distance)
            dt = .001
            positions = [distance*profile.fraction(t*dt)
                         for t in range(math.ceil(profile.duration/dt)+2)]
            velocities = [(b-a)/dt for a, b in zip(positions, positions[1:])]
            accelerations = [(b-a)/dt for a, b in zip(velocities, velocities[1:])]
            self.assertGreaterEqual(min(velocities), -1e-7)
            self.assertLessEqual(max(velocities), COUNTS_PER_SECOND+1e-7)
            self.assertLessEqual(max(map(abs, accelerations)), ACCELERATION_COUNTS_PER_SECOND2+1e-5)
            self.assertAlmostEqual(positions[-1], distance)
            self.assertAlmostEqual(positions[0], 0)

    def test_longer_goal_does_not_make_initial_acceleration_slower(self):
        for now in (.1, .5, 1, 1.5):
            short, long = JointTrajectory(30), JointTrajectory(421)
            self.assertAlmostEqual(short.distance*short.fraction(now), long.distance*long.fraction(now))

    def test_small_ramp_errors_do_not_arm_stall_before_meaningful_lead(self):
        watch = StallWatch([1525])
        for now, goal in ((0, 1529), (1, 1530), (2, 1531), (3, 1532)):
            watch.update(0, 1525, goal, now, final_goal=1946)
        watch.update(0, 1525, 1533, 4, final_goal=1946)
        watch.update(0, 1525, 1537, 4.9, final_goal=1946)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            watch.update(0, 1525, 1537, 5.1, final_goal=1946)

    def test_small_final_goal_still_has_stall_protection(self):
        watch = StallWatch([1525])
        watch.update(0, 1525, 1530, 0, final_goal=1530)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            watch.update(0, 1525, 1530, 1.1, final_goal=1530)

    def test_jitter_does_not_hide_armed_stall(self):
        watch = StallWatch([1525])
        watch.update(0, 1525, 1537, 0, final_goal=1946)
        watch.update(0, 1526, 1537, .5, final_goal=1946)
        watch.update(0, 1525, 1537, .9, final_goal=1946)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            watch.update(0, 1526, 1537, 1.1, final_goal=1946)

    def test_already_at_goal_is_reported_without_enabling_torque(self):
        plant = Plant()
        raw = tuple(map(round, plant.positions))
        reports = []
        with patch("lamp_kinematics.motion.time.monotonic", plant.monotonic):
            outcome = execute(plant, plant.arm, {"start": raw, "end": raw}, plant, reports.append)
        self.assertEqual(outcome["status"], "already_at_goal")
        self.assertEqual(plant.writes, [])
        self.assertTrue(any("Already at goal" in r for r in reports))
        self.assertTrue(plant.stopped)

    def test_load_alarm_and_sustained_heat_keep_trigger_and_inhibit_writes(self):
        from lamp_kinematics.motion import plan_test
        for field, alarm in (("temperature", 70), ("load", 700)):
            with self.subTest(field=field):
                class AlarmPlant(Plant):
                    def feedback(self, ident):
                        f = super().feedback(ident)
                        if ident == 3 and self.time >= .8 and (field == "temperature" or not self.fault_seen):
                            f[field] = alarm
                            self.fault_seen = True
                        return f

                plant = AlarmPlant()
                plan = plan_test(plant.arm, tuple(map(round, plant.positions)), .2)
                reports = []
                with patch("lamp_kinematics.motion.time.monotonic", plant.monotonic):
                    with self.assertRaises(ServoFault) as raised:
                        execute(plant, plant.arm, plan, plant, reports.append)
                self.assertIn(f"{field}={alarm}", str(raised.exception))
                self.assertEqual(raised.exception.feedback[field], alarm)
                self.assertEqual(raised.exception.ident, 3)
                diagnostic = next(json.loads(r.removeprefix("fault diagnostics "))
                                  for r in reports if r.startswith("fault diagnostics "))
                self.assertEqual(diagnostic["trigger"][field], alarm)
                self.assertEqual(len(diagnostic["subsequent"]), 3)
                if field == "load":
                    self.assertTrue(all(f[field] < alarm for f in diagnostic["subsequent"]))
                self.assertFalse(any(t >= .8 and ident == 3 for t, _, ident, _ in plant.writes))
                self.assertTrue(plant.stopped)

    def test_observed_temperature_spike_does_not_interrupt_a_healthy_move(self):
        from lamp_kinematics.motion import plan_test

        class SpikePlant(Plant):
            def feedback(self, ident):
                f = super().feedback(ident)
                if ident == 3 and self.time >= .8 and not self.fault_seen:
                    self.fault_seen = True
                    f["temperature"] = 82
                return f

        plant = SpikePlant()
        plan = plan_test(plant.arm, tuple(map(round, plant.positions)), .2)
        reports = []
        with patch("lamp_kinematics.motion.time.monotonic", plant.monotonic):
            outcome = execute(plant, plant.arm, plan, plant, reports.append)
        self.assertEqual(outcome["status"], "completed")
        diagnostic = next(json.loads(r.removeprefix("temperature diagnostics "))
                          for r in reports if r.startswith("temperature diagnostics "))
        self.assertEqual(diagnostic["rejected"]["temperature"], 82)
        self.assertEqual(len(diagnostic["confirmation"]), 3)
        self.assertTrue(all(f["temperature"] == f["temperature_direct"] == 35
                            for f in diagnostic["confirmation"]))


if __name__ == "__main__":
    unittest.main()
