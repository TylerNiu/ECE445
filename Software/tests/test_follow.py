import threading
import unittest
from unittest.mock import Mock, patch

from lamp_kinematics.follow import FingerTarget, FollowMotionGuard, GestureDistance, run_follow
from lamp_kinematics.servo_bus import ServoFault
from lamp_kinematics.model import IKError
from lamp_kinematics.safety import SafetyViolation


class FingerFollowTests(unittest.TestCase):
    def guard(self):
        arm = Mock()
        arm.raw_deltas.side_effect = lambda a, b: tuple(x-y for x, y in zip(a, b))
        safety, bus = Mock(), Mock()
        goals = [1000, 1000, 1358, 1000]
        bus.read.side_effect = lambda ident, address, count: goals[ident-1].to_bytes(2, 'little')
        guard = FollowMotionGuard(arm, safety)
        guard.commanded([1000, 1000, 1428, 1000], goals, 0.)
        return guard, safety, bus, goals

    def test_reported_retarget_braking_can_pass_old_goal_without_static_interval_fault(self):
        guard, safety, bus, _ = self.guard()
        # Reported case: goal changed downward while ID3 was still travelling
        # upward. The measured step is within the selected speed + encoder slack.
        guard.observe(bus, [1000, 1000, 1455, 1000], .2)
        self.assertEqual(guard.raw[2], 1455)
        safety.validate_raw_transition.assert_called_once()

    def test_excessive_movement_still_faults(self):
        guard, _, bus, _ = self.guard()
        with self.assertRaisesRegex(ServoFault, 'excessive tracking movement'):
            guard.observe(bus, [1000, 1000, 1600, 1000], .1)

    def test_motion_guard_scales_with_selected_higher_speed(self):
        guard, _, bus, _ = self.guard()
        guard.speed_raw = 512  # 45 degrees/s.
        guard.observe(bus, [1000, 1000, 1478, 1000], .1)
        self.assertEqual(guard.raw[2], 1478)

    def test_unexpected_motor_goal_still_faults(self):
        guard, _, bus, goals = self.guard()
        goals[2] = 3000
        with self.assertRaisesRegex(ServoFault, 'goal changed unexpectedly'):
            guard.observe(bus, [1000, 1000, 1430, 1000], .1)

    def test_unsafe_swept_or_remaining_motion_still_faults(self):
        guard, safety, bus, _ = self.guard()
        safety.validate_raw_transition.side_effect = SafetyViolation('tabletop collision')
        with self.assertRaisesRegex(SafetyViolation, 'tabletop collision'):
            guard.observe(bus, [1000, 1000, 1430, 1000], .1)

    def test_confirmation_smoothing_loss_and_stale_frames(self):
        target = FingerTarget()
        for stamp in (1., 1.1):
            target.update({'point_mm': (100, 0, 0), 'captured_at': stamp})
        with self.assertRaisesRegex(ValueError, 'three confirmed'):
            target.read(1.1)
        target.update({'point_mm': (110, 0, 0), 'captured_at': 1.2})
        point, stamp, _ = target.read(1.2)
        self.assertTrue(100 < point[0] < 110)
        target.update({'point_mm': (999, 0, 0), 'captured_at': 1.1})
        self.assertEqual(target.read(1.2), (point, stamp, None))  # Old frames cannot move the target.
        with self.assertRaisesRegex(ValueError, 'stale'):
            target.read(1.71)
        target.update(None)
        with self.assertRaisesRegex(ValueError, 'absent'):
            target.read(1.2)

    def exercise(self, *, loss=False, unsafe=False, bad_readback=False, health_fault=False, reacquire=False, stationary=False, initially_missing=False, recover_unreachable=False, speed=14, elevated=False, vary_distance=False, gesture=None, speed_after=None, finish_lift=False):
        stop = threading.Event()
        clock = [0.]
        sent, previews, holds = [], [], []
        arm = Mock(counts=4096, lengths=(150, 120, 59), height=100)
        arm.continuous_raw.side_effect = lambda raw: tuple(raw)
        arm.raw_deltas.side_effect = lambda a, b: tuple(x-y for x, y in zip(a, b))
        safety = Mock(floor_clearance=10, table_z=0.)
        goals = [1000]*4
        bus = Mock()
        def read(ident, address, count):
            return b'\x01' if address == 40 else b'\x00' if address == 33 else (goals[ident-1]+int(bad_readback and bool(sent))).to_bytes(2, 'little')
        def position(ident, goal, speed, *, acceleration=1):
            goals[ident-1] = goal
            sent.append((ident, goal, speed, clock[0]))
        bus.read.side_effect = read
        bus.position.side_effect = position
        monitor = Mock()
        def feedback(*args):
            if health_fault and sent:
                raise ServoFault('temperature fault', 2, inhibit_writes=True)
            raw = (1000, 1000, 1000, 1020) if finish_lift and clock[0] >= .48 else (1000,)*4
            return [dict(raw=r, temperature=30, load=0, voltage=12.2) for r in raw]
        monitor.read.side_effect = feedback
        target = Mock()
        def target_read():
            if initially_missing or (loss and sent and (not reacquire or clock[0] < .3)):
                raise ValueError('Finger lost')
            label = None if finish_lift and clock[0] >= .36 else gesture
            return (100+(0 if stationary else clock[0]*50), 0, 150 if elevated else 0), clock[0], label
        target.read.side_effect = target_read
        def wait(seconds):
            clock[0] += seconds
            if clock[0] > (.75 if finish_lift else .55):
                stop.set()
        stop.wait = wait
        def planner(arm, safety, start, xy, elevation, azimuth, **kw):
            if unsafe and (not recover_unreachable or clock[0] < .3):
                raise IKError('collision: no safe IK')
            if vary_distance and .1 <= clock[0] < .35 and kw['distance_mm'] > 200:
                raise IKError('Target needs shorter distance')
            return {'start': start, 'end': (1010+round(clock[0]*50),)*4, 'camera_target_distance_mm': kw['distance_mm']}
        def spatial_planner(*args, **kwargs):
            self.assertEqual(args[3][2], 150)
            return planner(*args, **kwargs)
        with patch('lamp_kinematics.follow.time.monotonic', lambda: clock[0]), \
             patch('lamp_kinematics.follow.plan_table', planner), \
             patch('lamp_kinematics.follow.plan_spatial', spatial_planner), \
             patch('lamp_kinematics.follow.plan_look_forward',
                   return_value={'end': (1000, 1000, 1000, 1020), 'beam_azimuth_deg': 0.}), \
             patch('lamp_kinematics.follow.hold_direct', side_effect=lambda *a: holds.append(a) or 'hold acknowledged'):
            try:
                run_follow(bus, arm, safety, monitor, target,
                           {'distance_mm': 250 if vary_distance else 200, 'elevation': 45, 'azimuth': 0,
                            'auto_angles': False, 'speed_deg_s': speed},
                           stop, lambda: False, lambda r: None, previews.append, lambda m: None,
                           gesture_speed=lambda: speed_after if speed_after is not None and clock[0] >= .3 else 50.)
            except Exception as exc:
                return sent, previews, holds, exc, safety
        return sent, previews, holds, None, safety

    def test_sphere_target_uses_spatial_ik_at_selected_distance(self):
        sent, previews, _, error, safety = self.exercise(elevated=True)
        self.assertIsNone(error)
        self.assertTrue(sent)
        self.assertTrue(previews)
        self.assertTrue(all(p['tracking_surface'] == 'sphere' and
                            p['camera_target_distance_mm'] == 200 for p in previews))
        safety.validate_raw_transition.assert_called()

    def test_follow_falls_back_then_returns_to_preferred_distance(self):
        for elevated in (False, True):
            with self.subTest(elevated=elevated):
                _, previews, _, error, _ = self.exercise(elevated=elevated, vary_distance=True)
                self.assertIsNone(error)
                distances = [p['camera_target_distance_mm'] for p in previews]
                self.assertEqual(distances[0], 250)
                self.assertIn(200, distances)
                self.assertEqual(distances[-1], 250)
                self.assertTrue(all(p['preferred_camera_target_distance_mm'] == 250 for p in previews))

    def test_gestures_replan_even_if_target_stays_still(self):
        for gesture, direction in (('fist', -1), ('open_palm', 1)):
            with self.subTest(gesture=gesture):
                _, previews, _, error, _ = self.exercise(stationary=True, gesture=gesture, speed_after=100.)
                self.assertIsNone(error)
                distances = [p['preferred_camera_target_distance_mm'] for p in previews]
                self.assertEqual(distances[0], 200)
                steps = [direction*(b-a) for a, b in zip(distances, distances[1:])]
                self.assertGreater(len(steps), 3)
                self.assertTrue(all(0 < step < 3.1 for step in steps))
                self.assertLess(steps[0], steps[-1])

    def test_v_sign_sends_one_level_pose_after_confirmation(self):
        sent, previews, holds, error, _ = self.exercise(stationary=True, gesture='victory')
        self.assertIsNone(error)
        self.assertEqual(len(previews), 1)
        self.assertTrue(previews[0]['look_forward'])
        self.assertEqual(previews[0]['preferred_camera_target_distance_mm'], 200)
        self.assertEqual(len(sent), 4)
        self.assertTrue(all(write[3] >= .3 for write in sent))
        self.assertEqual(len(holds), 1)

    def test_v_sign_resumes_sphere_follow_only_after_encoders_reach_level(self):
        sent, previews, _, error, _ = self.exercise(stationary=True, gesture='victory',
                                                    finish_lift=True, elevated=True)
        self.assertIsNone(error)
        self.assertEqual([p['look_forward'] for p in previews], [True, False])
        self.assertEqual(previews[1]['tracking_surface'], 'sphere')
        self.assertGreaterEqual(min(write[3] for write in sent[4:]), .48)

    def test_gesture_ignores_duplicate_frames_and_respects_bounds(self):
        gesture = GestureDistance(495., 10.)
        for stamp in (0., 0., .1):
            self.assertIsNone(gesture.update('open_palm', stamp))
        self.assertAlmostEqual(gesture.update('open_palm', .2), 496.1)
        self.assertAlmostEqual(gesture.update('open_palm', .3), 499.4)
        self.assertEqual(gesture.update('open_palm', .4), 500.)
        self.assertIsNone(gesture.update('open_palm', .7))
        gesture.lost()
        for stamp in (.8, .9):
            self.assertIsNone(gesture.update('fist', stamp))
        self.assertAlmostEqual(gesture.update('fist', 1.), 498.9)

    def test_gesture_release_eases_to_stop_but_tracking_loss_halts_immediately(self):
        gesture = GestureDistance(250., 10.)
        for i in range(5):
            gesture.update('open_palm', i/10)
        before_release = gesture.distance
        gesture.update(None, .5)
        self.assertGreater(gesture.distance, before_release)
        self.assertGreater(gesture.velocity, 0)
        self.assertLess(gesture.velocity, 50)
        gesture.update(None, .6)
        gesture.update(None, .7)
        self.assertEqual(gesture.velocity, 0)
        self.assertIsNone(gesture.update(None, .8))
        for i in range(9, 13):
            gesture.update('fist', i/10)
        before_loss = gesture.distance
        gesture.lost()
        self.assertIsNone(gesture.update(None, 1.3))
        self.assertEqual(gesture.distance, before_loss)

    def test_retargets_while_actual_motors_have_not_reached_old_goal(self):
        sent, previews, holds, error, safety = self.exercise()
        self.assertIsNone(error)
        self.assertGreaterEqual(len(previews), 2)
        self.assertNotEqual(previews[0]['end'], previews[1]['end'])
        self.assertTrue(all(p['camera_target_distance_mm'] == 200 for p in previews))
        self.assertTrue(all(s[2] == 159 for s in sent))
        self.assertEqual(len(holds), 1)
        self.assertGreaterEqual(safety.validate_raw_transition.call_count, 2)
        self.assertTrue(any(call.args[1] == previews[0]['end']
                            for call in safety.validate_raw_transition.call_args_list))

    def test_tracking_loss_retains_last_goal_until_user_stop(self):
        sent, _, holds, error, _ = self.exercise(loss=True)
        self.assertIsNone(error)
        self.assertEqual(len(sent), 4)  # Finish the already certified joint goal.
        self.assertEqual(len(holds), 1)  # Only the explicit STOP ends the session.

    def test_follow_sends_selected_speed_to_all_four_motors(self):
        sent, previews, _, error, _ = self.exercise(speed=45)
        self.assertIsNone(error)
        self.assertEqual({s[0] for s in sent}, {1, 2, 3, 4})
        self.assertTrue(all(s[2] == 512 for s in sent))
        self.assertTrue(all(p['speed_deg_s'] == 45 for p in previews))

    def test_reacquisition_resumes_in_same_session(self):
        sent, previews, holds, error, _ = self.exercise(loss=True, reacquire=True)
        self.assertIsNone(error)
        self.assertGreaterEqual(len(previews), 2)
        self.assertTrue(any(s[3] >= .3 for s in sent))
        self.assertEqual(len(holds), 1)

    def test_stationary_finger_does_not_stop_session_or_repeat_commands(self):
        sent, previews, holds, error, _ = self.exercise(stationary=True)
        self.assertIsNone(error)
        self.assertEqual(len(previews), 1)
        self.assertEqual(len(sent), 4)
        self.assertEqual(len(holds), 1)

    def test_start_without_finger_waits_without_motor_writes(self):
        sent, previews, holds, error, _ = self.exercise(initially_missing=True)
        self.assertIsNone(error)
        self.assertEqual((sent, previews, holds), ([], [], []))

    def test_unsafe_plan_cannot_write_or_enable_motors(self):
        sent, _, holds, error, _ = self.exercise(unsafe=True)
        self.assertIsNone(error)
        self.assertEqual(sent, [])
        self.assertEqual(holds, [])

    def test_unreachable_finger_then_reachable_target_resumes_ik_and_motion(self):
        sent, previews, holds, error, _ = self.exercise(unsafe=True, recover_unreachable=True)
        self.assertIsNone(error)
        self.assertGreaterEqual(len(previews), 1)
        self.assertEqual(len(sent), 4)
        self.assertTrue(all(s[3] >= .3 for s in sent))
        self.assertEqual(len(holds), 1)

    def test_bad_goal_readback_holds_partial_command(self):
        sent, _, holds, error, _ = self.exercise(bad_readback=True)
        self.assertRegex(str(error), 'readback mismatch')
        self.assertEqual(len(sent), 1)
        self.assertEqual(len(holds), 1)

    def test_native_health_fault_stops_and_skips_faulted_joint_hold(self):
        sent, _, holds, error, _ = self.exercise(health_fault=True)
        self.assertRegex(str(error), 'temperature fault')
        self.assertEqual(len(sent), 4)
        self.assertEqual(holds[0][-1], (2,))


if __name__ == '__main__':
    unittest.main()
