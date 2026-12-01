"""Execute the actual controller against a simulated stiction/slow-servo plant."""
import math
from dataclasses import replace
import unittest
from unittest.mock import patch

from lamp_kinematics import Arm
from lamp_kinematics.live_test import MAX_LEAD_RAW, bounded_goal, execute, plan_test
from lamp_kinematics.servo_bus import ServoFault


class Plant:
    def __init__(self, blocked=False, stop_at=None, fault_at=None, breakaway=5, startup_friction_only=False):
        # Replay the original horizontal-reference hardware log independently
        # of later changes to the real arm's HOME calibration.
        self.arm = replace(Arm.load(), home=(2967, 862, 2096, 1326),
                           home_angles=(0, 0, 0, 0), geometry_offsets=(0, 0, 0, 0), signs=(1, -1, 1, 1))
        self.positions = [2964., 852., 2067., 1268.]
        self.goals = list(map(round, self.positions))
        self.moving = [False]*4
        self.speed_limits = [10]*4
        self.setup_speeds = []
        self.stopped = False
        self.time = 0.
        self.blocked = blocked
        self.breakaway = breakaway
        self.startup_friction_only = startup_friction_only
        self.stop_at = stop_at
        self.fault_at = fault_at
        self.fault_seen = False
        self.writes = []
        self.leads = []

    def monotonic(self):
        return self.time

    def is_set(self):
        return self.stopped

    def set(self):
        self.stopped = True

    def wait(self, seconds):
        self.time += seconds
        if self.time > 60:
            raise AssertionError("Controller failed to terminate")
        for i in range(4):
            error = self.goals[i] - self.positions[i]
            if abs(error) >= self.breakaway:
                self.moving[i] = True  # static friction needs more than old 4-count lead
            if self.moving[i] and not self.blocked:
                self.positions[i] += math.copysign(min(abs(error), self.speed_limits[i]*seconds), error)
                if abs(error) < 0.5 and not self.startup_friction_only:
                    self.moving[i] = False
        if self.stop_at is not None and self.time >= self.stop_at:
            self.set()

    def feedback(self, ident):
        if ident == 3 and self.fault_at is not None and self.time >= self.fault_at and not self.fault_seen:
            self.fault_seen = True
            raise ServoFault("ID3: injected overload flag", 3, 32)
        return {"raw": round(self.positions[ident-1]), "temperature": 35, "load": 40, "voltage": 12.2}

    def read(self, ident, address, length):
        if (address, length) == (63, 1):
            return bytes((35,))
        assert address == 33
        return b"\x00"

    def write(self, ident, address, data):
        self.writes.append((self.time, "torque", ident, data[0]))

    def position(self, ident, raw, speed=10, *, acceleration=1):
        self.writes.append((self.time, "hold/setup", ident, raw))
        self.goals[ident-1] = raw
        self.speed_limits[ident-1] = speed
        self.setup_speeds.append((ident, speed))

    def goal(self, ident, raw):
        self.writes.append((self.time, "goal", ident, raw))
        self.leads.append(abs(raw - round(self.positions[ident-1])))
        self.goals[ident-1] = raw


class MotionExecutionTests(unittest.TestCase):
    def run_plant(self, plant):
        plan = plan_test(plant.arm, tuple(map(round, plant.positions)), 0.2)
        reports = []
        with patch("lamp_kinematics.live_test.time.monotonic", plant.monotonic):
            execute(plant, plant.arm, plan, plant, reports.append)
        return plan, reports

    def test_bounded_lead_can_overcome_simulated_friction_without_speed_increase(self):
        plant = Plant()
        plan, reports = self.run_plant(plant)
        self.assertTrue(any("completed" in r for r in reports))
        self.assertTrue(plant.stopped)
        self.assertLessEqual(max(plant.leads), MAX_LEAD_RAW)
        self.assertTrue(any(v > 4 for v in plant.leads))
        self.assertTrue(all(abs(p-g) <= 2 for p, g in zip(plant.positions, plan["end"])))

    def test_blocked_plant_still_stops_and_holds(self):
        plant = Plant(blocked=True)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            self.run_plant(plant)
        self.assertTrue(plant.stopped)
        self.assertLess(plant.time, 5)
        self.assertEqual(plant.goals, list(map(round, plant.positions)))

    def test_mid_motion_stop_sends_no_further_motion_goals_or_home(self):
        plant = Plant(stop_at=1.6)
        self.run_plant(plant)
        self.assertFalse(any(t >= 1.6 and kind == "goal" for t, kind, _, _ in plant.writes))
        self.assertEqual(plant.goals, list(map(round, plant.positions)))
        self.assertNotEqual(plant.goals, list(plant.arm.home))

    def test_overload_is_latched_even_if_subsequent_status_clears(self):
        plant = Plant(fault_at=0.8)
        with self.assertRaisesRegex(ServoFault, "Hold not confirmed"):
            self.run_plant(plant)
        self.assertFalse(any(t >= .8 and ident == 3 for t, _, ident, _ in plant.writes))
        self.assertTrue(plant.stopped)

    def test_goals_stay_on_planned_segment_and_within_lead(self):
        for fraction in (0, .1, .5, 1):
            for start, end in ((1000, 1030), (1030, 1000)):
                for actual in range(995, 1036):
                    goal = bounded_goal(start, end, fraction, actual)
                    self.assertTrue(min(start, end) <= goal <= max(start, end))
                    self.assertLessEqual(abs(actual-goal), MAX_LEAD_RAW)
        with self.assertRaises(ServoFault):
            bounded_goal(1000, 1030, .5, 1100)

    def test_end_residual_of_three_counts_completes_instead_of_stalling(self):
        class ResidualPlant(Plant):
            def wait(self, seconds):
                self.time += seconds
                for i in range(4):
                    error = self.goals[i] - self.positions[i]
                    if abs(error) > 3:
                        amount = min(abs(error)-3, 10*seconds)
                        self.positions[i] += math.copysign(amount, error)
        plant = ResidualPlant()
        plan, reports = self.run_plant(plant)
        self.assertTrue(any("completed" in s for s in reports))
        self.assertTrue(any("result " in s for s in reports))
        self.assertTrue(all(abs(p-g) <= 3 for p, g in zip(plant.positions, plan["end"])))

    def workspace_plant(self, **kwargs):
        plant = Plant(**kwargs)
        plant.arm = replace(Arm.load(), home=(2964, 850, 2057, 1291),
                            low=(1975, 93, 1236, 1006), high=(3909, 1685, 2942, 2257),
                            home_angles=(0, 90, 0, 0), geometry_offsets=(0, 0, 0, 0))
        plant.positions = [2984., 731., 1525., 2100.]
        plant.goals = list(map(round, plant.positions))
        return plant

    def run_workspace_plant(self, plant, **options):
        # Actual start/goal captured from the user's failed Start command.
        plan = {"start": tuple(map(round, plant.positions)), "end": (2995, 315, 1946, 2254)}
        reports = []
        with patch("lamp_kinematics.motion.time.monotonic", plant.monotonic):
            execute(plant, plant.arm, plan, plant, reports.append, **options)
        return plan, reports

    def test_reported_workspace_move_survives_small_error_breakaway(self):
        plant = self.workspace_plant(breakaway=8, startup_friction_only=True)
        plan, reports = self.run_workspace_plant(plant)
        self.assertTrue(any("completed" in r for r in reports))
        self.assertLessEqual(max(plant.leads), MAX_LEAD_RAW)
        self.assertTrue(all(abs(p-g) <= 3 for p, g in zip(plant.positions, plan["end"])))

    def test_reported_workspace_move_still_stops_if_blocked(self):
        plant = self.workspace_plant(blocked=True, breakaway=8)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            self.run_workspace_plant(plant)
        self.assertTrue(plant.stopped)
        self.assertLess(plant.time, 4)
        self.assertEqual(plant.goals, list(map(round, plant.positions)))

    def test_persistent_final_stiction_above_tolerance_remains_a_fault(self):
        plant = self.workspace_plant(breakaway=8)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            self.run_workspace_plant(plant)
        self.assertTrue(plant.stopped)
        self.assertEqual(plant.goals, list(map(round, plant.positions)))

    def test_stop_during_workspace_ramp_still_cancels_and_holds(self):
        plant = self.workspace_plant(stop_at=2.1, breakaway=8)
        self.run_workspace_plant(plant)
        self.assertFalse(any(t >= 2.1 and kind == "goal" for t, kind, _, _ in plant.writes))
        self.assertEqual(plant.goals, list(map(round, plant.positions)))

    def test_faster_workspace_profile_updates_real_servo_cap_and_finishes(self):
        from lamp_kinematics.motion import WORKSPACE_MOTION
        plant = self.workspace_plant(breakaway=8, startup_friction_only=True)
        plan, reports = self.run_workspace_plant(plant, settings=WORKSPACE_MOTION)
        self.assertTrue(any("completed" in r for r in reports))
        self.assertLess(plant.time, 12)
        self.assertEqual(plant.setup_speeds[:4], [(i, 80) for i in range(1, 5)])
        self.assertEqual(plant.setup_speeds[-4:], [(i, 10) for i in range(1, 5)])
        self.assertLessEqual(max(plant.leads), MAX_LEAD_RAW)
        self.assertTrue(all(abs(p-g) <= 3 for p, g in zip(plant.positions, plan["end"])))

    def test_faster_workspace_profile_still_stops_on_stop_or_jam(self):
        from lamp_kinematics.motion import WORKSPACE_MOTION
        blocked = self.workspace_plant(blocked=True)
        with self.assertRaisesRegex(ServoFault, "stalled"):
            self.run_workspace_plant(blocked, settings=WORKSPACE_MOTION)
        self.assertTrue(blocked.stopped)
        self.assertLess(blocked.time, 3)
        self.assertEqual(blocked.goals, list(map(round, blocked.positions)))
        stopped = self.workspace_plant(stop_at=.7, startup_friction_only=True)
        self.run_workspace_plant(stopped, settings=WORKSPACE_MOTION)
        self.assertFalse(any(t >= .7 and kind == "goal" for t, kind, _, _ in stopped.writes))
        self.assertEqual(stopped.goals, list(map(round, stopped.positions)))
