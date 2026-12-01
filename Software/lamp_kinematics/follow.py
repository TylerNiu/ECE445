"""Latest-frame finger following; the serial worker owns every motor operation."""
import math
import threading
import time

from .direct_motion import SPEED_RAW, hold_direct
from .model import finite, IKError
from .planning import plan_table, plan_table_auto
from .safety import SafetyViolation
from .servo_bus import ServoFault
from .servo_routes import require_verified_route
from .motor_speed import DEFAULT_SPEED_DEG_S, speed_to_raw


class FingerTarget:
    """No frame backlog. Confirm detections, smooth in world space, expire on loss."""
    def __init__(self):
        self.lock = threading.Lock()
        self.point = self.stamp = self.first = None
        self.count = 0

    def update(self, ray):
        with self.lock:
            if ray is None:
                self.point = self.stamp = self.first = None
                self.count = 0
                return
            point = finite(ray['point_mm'], 3)
            stamp, = finite((ray['captured_at'],), 1)
            if self.stamp is not None and stamp <= self.stamp:
                return
            if self.stamp is None or stamp-self.stamp > .5 or math.dist(point, self.point) > 80:
                self.point, self.first, self.count = point, stamp, 1
            else:
                alpha = 1-math.exp(-(stamp-self.stamp)/.15)
                self.point = tuple(a+alpha*(b-a) for a, b in zip(self.point, point))
                self.count += 1
            self.stamp = stamp

    def read(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.stamp is None or not 0 <= now-self.stamp <= .5:
                raise ValueError('Finger absent or camera stale')
            if self.count < 3 or self.stamp-self.first < .15:
                raise ValueError('Waiting for three confirmed finger frames')
            return self.point, self.stamp


class TrackingUnavailable(Exception):
    pass


class FollowMotionGuard:
    """Changing targets do not define a static interval that motion must stay in.

    Watch measured speed, acknowledged goals, and the swept/remaining joint box
    instead. A small goal overshoot is permitted only while these checks pass.
    """
    def __init__(self, arm, safety, speed_raw=SPEED_RAW):
        self.arm, self.safety = arm, safety
        self.speed_raw = speed_raw
        self.raw = self.sample_at = self.goals = None

    def commanded(self, raw, goals, now):
        if self.raw is None:
            self.raw, self.sample_at = tuple(raw), now
        self.goals = list(goals)

    def observe(self, bus, raw, now):
        if self.goals is None:
            return
        elapsed = max(0., now-self.sample_at)
        # Encoder stepping, polling jitter and servo regulation need finite
        # slack; the travel bound still grows only with the selected speed.
        allowed = self.speed_raw*elapsed+12
        for ident, delta in enumerate(self.arm.raw_deltas(raw, self.raw), 1):
            if abs(delta) > allowed:
                raise ServoFault(f'ID{ident}: excessive tracking movement '
                                 f'({abs(delta):.1f} counts in {elapsed:.3f}s; allowed {allowed:.1f})', ident)
        for ident, goal in enumerate(self.goals, 1):
            actual_goal = int.from_bytes(bus.read(ident, 42, 2), 'little')
            if actual_goal != goal:
                raise ServoFault(f'ID{ident}: tracking goal changed unexpectedly '
                                 f'(expected={goal}, actual={actual_goal})', ident)
        self.safety.validate_raw_transition(self.raw, raw, self.goals)
        self.raw, self.sample_at = tuple(raw), now


def run_follow(bus, arm, safety, monitor, target, settings, stop, cancelled,
               telemetry, preview, report, initially_active=False, status=None):
    """Retarget at up to 5 Hz without waiting for the previous move to finish.

    Every new goal certifies independent joint travel including existing goals.
    Missing/invalid detections retain the last certified motor goal. Following
    remains enabled and reacquires automatically; motor safety faults still stop.
    """
    distance, elevation, azimuth = finite((settings['distance_mm'], settings['elevation'], settings['azimuth']), 3)
    if distance <= safety.floor_clearance or not 0 < elevation <= 90:
        raise ValueError('Use a positive distance above floor clearance and tilt in (0, 90].')
    planner = plan_table_auto if settings['auto_angles'] else plan_table
    speed_deg_s = settings.get('speed_deg_s', DEFAULT_SPEED_DEG_S)
    speed_raw = speed_to_raw(speed_deg_s, arm.counts)
    active, fault = initially_active, None
    motion_guard = FollowMotionGuard(arm, safety, speed_raw)
    last_read = -math.inf
    last_target = None
    next_plan = 0.
    rows = None
    previous_status = None

    def notify(message):
        nonlocal previous_status
        if message != previous_status:
            (status or report)(message)
            previous_status = message

    def fresh():
        try:
            return target.read()
        except ValueError:
            return None

    def check():
        nonlocal rows, last_read
        if stop.is_set() or cancelled():
            return True
        now = time.monotonic()
        if now-last_read >= .08:
            rows = monitor.read(bus, arm)
            raw = tuple(r['raw'] for r in rows)
            telemetry(rows)
            safety.check_raw(raw)
            motion_guard.observe(bus, raw, now)
            last_read = now
        return False

    def planning_check():
        if check():
            return True
        if fresh() is None:
            raise TrackingUnavailable()
        return False

    try:
        while not check():
            detection = fresh()
            if detection is None:
                notify('FOLLOW ENABLED — waiting for finger; retaining last safe motor target.')
                stop.wait(.03)
                continue
            point, _ = detection
            if previous_status and 'waiting for finger' in previous_status:
                notify('FOLLOW ENABLED — finger reacquired; updating automatically.')
            if time.monotonic() < next_plan or (last_target is not None and math.dist(point, last_target) < 3):
                stop.wait(.03)
                continue
            start = tuple(r['raw'] for r in rows)
            try:
                plan = planner(arm, safety, start, point[:2], elevation, azimuth,
                               distance_mm=distance, independent=True, cancelled=planning_check)
            except TrackingUnavailable:
                continue
            except (IKError, SafetyViolation) as exc:
                if check():
                    break
                notify('FOLLOW ENABLED — target skipped; retaining last safe goal: '+str(exc))
                next_plan = time.monotonic()+.5
                stop.wait(.03)
                continue
            if check():
                break
            detection = fresh()
            if detection is None:
                continue
            latest, _ = detection
            if math.dist(latest, point) > 10:
                continue  # Discard a plan overtaken by a newer detection.
            actual_rows = monitor.read(bus, arm)
            actual = tuple(r['raw'] for r in actual_rows)
            telemetry(actual_rows)
            motion_guard.observe(bus, actual, time.monotonic())
            end = tuple(plan['end'])
            torque = [bus.read(i, 40, 1)[0] for i in range(1, 5)]
            previous = tuple(int.from_bytes(bus.read(i, 42, 2), 'little') if torque[i-1] else actual[i-1]
                             for i in range(1, 5))
            require_verified_route(arm, actual, previous, check_target_margin=False)
            try:
                safety.validate_raw_transition(actual, previous, end)
                require_verified_route(arm, actual, end)
            except (SafetyViolation, ServoFault) as exc:
                notify('FOLLOW ENABLED — target skipped; retaining last safe goal: '+str(exc))
                next_plan = time.monotonic()+.5
                stop.wait(.03)
                continue
            for ident in range(1, 5):
                if bus.read(ident, 33, 1) != b'\x00':
                    raise ServoFault(f'ID{ident}: not position mode', ident)
            if check():
                break
            if fresh() is None:
                continue
            if max(map(abs, arm.raw_deltas(end, previous))) > 2 or not all(torque):
                motion_guard.commanded(actual, previous, time.monotonic())
                for ident, goal in enumerate(end, 1):
                    if check():
                        return
                    active = True  # Partial writes must also be held on STOP/fault.
                    bus.position(ident, goal, speed=speed_raw)
                    if int.from_bytes(bus.read(ident, 42, 2), 'little') != goal:
                        raise ServoFault(f'ID{ident}: follow goal readback mismatch', ident)
                    motion_guard.goals[ident-1] = goal
                    if not stop.is_set() and not torque[ident-1]:
                        bus.write(ident, 40, (1,))
            preview({**plan, 'speed_deg_s': speed_deg_s, 'speed_raw': speed_raw})
            previous_status = None
            last_target = point
            next_plan = time.monotonic()+.2
    except Exception as exc:
        if stop.is_set() or cancelled():
            return
        fault = exc
        raise
    finally:
        stop.set()
        if active:
            skip = (fault.ident,) if isinstance(fault, ServoFault) and fault.inhibit_writes and fault.ident else ()
            held = hold_direct(bus, arm, monitor, skip)
            report(held)
            if 'HOLD UNCONFIRMED' in held:
                raise ServoFault(f'{fault or "Following stopped"}. {held}')
