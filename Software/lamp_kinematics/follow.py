"""Latest-frame finger following; the serial worker owns every motor operation."""
import math
import threading
import time

from .direct_motion import SPEED_RAW, hold_direct
from .model import finite, IKError
from .planning import plan_look_forward, plan_spatial, plan_table, plan_table_auto
from .safety import SafetyViolation
from .servo_bus import ServoFault
from .servo_routes import require_verified_route
from .motor_speed import DEFAULT_SPEED_DEG_S, speed_to_raw, DEFAULT_ACCELERATION, validate_acceleration

MIN_GESTURE_SPEED = 5.
MAX_GESTURE_SPEED = 150.
DEFAULT_GESTURE_SPEED = 50.


class FingerTarget:
    """No frame backlog. Confirm detections, smooth in world space, expire on loss."""
    def __init__(self):
        self.lock = threading.Lock()
        self.point = self.stamp = self.first = None
        self.kind = None
        self.gesture = None
        self.count = 0

    def update(self, ray, surface=None):
        with self.lock:
            if ray is None:
                self.point = self.stamp = self.first = None
                self.count = 0
                return
            point = finite(ray['point_mm'], 3)
            stamp, = finite((ray['captured_at'],), 1)
            kind = ray.get('surface', 'table')
            if self.stamp is not None and stamp <= self.stamp:
                return
            if (self.stamp is None or kind != self.kind or stamp-self.stamp > .5
                    or math.dist(point, self.point) > 80):
                self.point, self.first, self.count = point, stamp, 1
            else:
                alpha = 1-math.exp(-(stamp-self.stamp)/.15)
                self.point = tuple(a+alpha*(b-a) for a, b in zip(self.point, point))
                if kind == 'sphere' and surface is not None:
                    x, y, z = self.point
                    h = z-surface.table_z
                    scale = surface.sphere_radius/math.hypot(x, y, h)
                    self.point = (x*scale, y*scale, surface.table_z+h*scale)
                self.count += 1
            self.stamp = stamp
            self.kind = kind
            self.gesture = ray.get('gesture')

    def read(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.stamp is None or not 0 <= now-self.stamp <= .5:
                raise ValueError('Finger absent or camera stale')
            if self.count < 3 or self.stamp-self.first < .15:
                raise ValueError('Waiting for three confirmed finger frames')
            return self.point, self.stamp, self.gesture


class GestureDistance:
    """Ramp stand-off velocity using distinct, fresh camera frames."""
    ACCELERATION_MM_S2 = 220.

    def __init__(self, initial, floor_clearance):
        self.minimum = max(floor_clearance+.001, min(initial, 100.))
        self.maximum = max(initial, 500.)
        self.distance = initial
        self.label = self.first = self.last = None
        self.count = 0
        self.velocity = 0.

    def update(self, label, stamp, speed=DEFAULT_GESTURE_SPEED):
        if self.last is not None and stamp <= self.last:
            return None
        gap = stamp-self.last if self.last is not None else math.inf
        if gap > .35:
            self.lost()
        if label != self.label or self.first is None:
            self.label, self.first, self.count = label, stamp, 0
        self.last = stamp
        self.count += 1
        if label == 'victory':
            self.velocity = 0.
            return None
        desired = 0.
        if self.count >= 3 and stamp-self.first >= .18:
            if label == 'fist':
                desired = -speed
            elif label == 'open_palm':
                desired = speed

        # Cap elapsed time so missed frames do not create a catch-up jump.
        elapsed = min(.15, gap)
        max_change = self.ACCELERATION_MM_S2*elapsed
        old_velocity = self.velocity
        self.velocity += max(-max_change, min(max_change, desired-self.velocity))
        change = (old_velocity+self.velocity)*elapsed/2
        updated = min(self.maximum, max(self.minimum, self.distance+change))
        if updated in (self.minimum, self.maximum):
            self.velocity = 0.
        if updated == self.distance:
            return None
        self.distance = updated
        return updated

    def lost(self):
        self.label, self.first, self.count = None, None, 0
        self.velocity = 0.

    def victory_confirmed(self):
        return self.label == 'victory' and self.count >= 3 and self.last-self.first >= .3


class TrackingUnavailable(Exception):
    pass


def plan_follow_distance(arm, safety, point, preferred, solve, cancelled):
    """Try the requested stand-off, then search outward in distance error."""
    if cancelled():
        raise TrackingUnavailable()
    try:
        return solve(preferred)
    except IKError as exc:
        exact_failure = exc

    # The camera stays within the combined link length of the shoulder.
    reach = sum(arm.lengths)
    shoulder_distance = math.dist(point, (0, 0, arm.height))
    low = max(safety.floor_clearance + .001, shoulder_distance - reach)
    high = shoulder_distance + reach
    if low > high:
        raise exact_failure
    center = min(high, max(low, preferred))
    coarse_step = 20.
    coarse = {low, high, center}
    coarse.update(center + i*coarse_step for i in
                  range(math.ceil((low-center)/coarse_step), math.floor((high-center)/coarse_step)+1))
    tried = {preferred}

    def find(distances):
        for distance in sorted(distances-tried, key=lambda d: (abs(d-preferred), d)):
            if cancelled():
                raise TrackingUnavailable()
            tried.add(distance)
            try:
                return distance, solve(distance)
            except IKError:
                continue
        return None

    result = find(coarse)
    if result is None:
        raise IKError(f'No safe distance substitute found. Requested {preferred:g} mm: {exact_failure}')
    distance, plan = result
    error = abs(distance-preferred)
    fine = {center + i*5. for i in range(math.ceil((max(low, preferred-error)-center)/5.),
                                        math.floor((min(high, preferred+error)-center)/5.)+1)}
    better = find({d for d in fine if error-coarse_step < abs(d-preferred) < error})
    return better[1] if better else plan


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
               telemetry, preview, report, initially_active=False, status=None, distance_changed=None,
               gesture_speed=None):
    """Retarget without waiting for the previous move to finish.

    Every new goal certifies independent joint travel including existing goals.
    Missing/invalid detections retain the last certified motor goal. Following
    remains enabled and reacquires automatically; motor safety faults still stop.
    """
    distance, elevation, azimuth = finite((settings['distance_mm'], settings['elevation'], settings['azimuth']), 3)
    if distance <= safety.floor_clearance or not 0 < elevation <= 90:
        raise ValueError('Use a positive distance above floor clearance and tilt in (0, 90].')
    planner = plan_table_auto if settings['auto_angles'] else plan_table
    table_z = safety.table_z
    speed_deg_s = settings.get('speed_deg_s', DEFAULT_SPEED_DEG_S)
    speed_raw = speed_to_raw(speed_deg_s, arm.counts)
    active, fault = initially_active, None
    acceleration = validate_acceleration(settings.get("acceleration", DEFAULT_ACCELERATION))
    motion_guard = FollowMotionGuard(arm, safety, speed_raw)
    last_read = -math.inf
    last_target = None
    last_distance = None
    gesture_distance = GestureDistance(distance, safety.floor_clearance)
    next_plan = 0.
    rows = None
    previous_status = None
    forward_goal = None
    forward_deadline = math.inf
    forward_reached_at = -math.inf
    victory_handled = False

    def notify(message):
        nonlocal previous_status
        if message != previous_status:
            (status or report)(message)
            previous_status = message

    def fresh():
        try:
            detection = target.read()
            return detection if detection[1] >= forward_reached_at else None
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

    try:
        while not check():
            if forward_goal is not None:
                raw = tuple(r['raw'] for r in rows)
                # Position regulation may settle a few counts short of the goal.
                if max(map(abs, arm.raw_deltas(raw, forward_goal))) <= 8:
                    forward_goal = None
                    forward_reached_at = last_read
                    last_target = None
                    next_plan = 0.
                    gesture_distance.lost()
                    notify('Level view reached. Finger following resumed.')
                else:
                    if time.monotonic() >= forward_deadline:
                        raise ServoFault('V-sign lift did not reach the level pose')
                    stop.wait(.03)
                    continue
            detection = fresh()
            if detection is None:
                gesture_distance.lost()
                notify('FOLLOW ENABLED — waiting for finger; retaining last safe motor target.')
                stop.wait(.03)
                continue
            point, stamp, gesture = detection
            victory = gesture == 'victory'
            speed = gesture_speed() if gesture_speed is not None else DEFAULT_GESTURE_SPEED
            new_distance = gesture_distance.update(gesture, stamp, speed)
            if victory:
                if victory_handled or not gesture_distance.victory_confirmed():
                    stop.wait(.03)
                    continue
            else:
                victory_handled = False
            if new_distance is not None:
                distance = new_distance
                next_plan = 0.
                if distance_changed is not None:
                    distance_changed(distance, gesture)
            if previous_status and 'waiting for finger' in previous_status:
                notify('FOLLOW ENABLED — finger reacquired; updating automatically.')
            if not victory and (time.monotonic() < next_plan or
                                (last_target is not None and distance == last_distance
                                 and math.dist(point, last_target) < 3)):
                stop.wait(.03)
                continue
            start = tuple(r['raw'] for r in rows)
            elevated = point[2] > table_z+1e-6

            def target_still_valid():
                detection = fresh()
                if detection is None:
                    return False
                latest, _, latest_gesture = detection
                if victory:
                    return latest_gesture == 'victory'
                return (latest_gesture != 'victory' and (latest[2] > table_z+1e-6) == elevated
                        and math.dist(latest, point) <= 10)

            def planning_check():
                if check():
                    return True
                if not target_still_valid():
                    raise TrackingUnavailable()
                return False

            def solve(candidate_distance):
                if elevated:
                    return plan_spatial(arm, safety, start, point, elevation, azimuth,
                                        distance_mm=candidate_distance, auto_angles=settings['auto_angles'],
                                        independent=True, cancelled=planning_check)
                return planner(arm, safety, start, point[:2], elevation, azimuth,
                               distance_mm=candidate_distance, independent=True, cancelled=planning_check)

            try:
                plan = (plan_look_forward(arm, safety, start, planning_check) if victory
                        else plan_follow_distance(arm, safety, point, distance, solve, planning_check))
            except TrackingUnavailable:
                continue
            except (IKError, SafetyViolation) as exc:
                if check():
                    break
                victory_handled = victory
                reason = 'V sign skipped' if victory else 'target skipped'
                notify(f'FOLLOW ENABLED — {reason}; retaining last safe goal: {exc}')
                next_plan = time.monotonic()+.5
                stop.wait(.03)
                continue
            if check():
                break
            if not target_still_valid():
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
                victory_handled = victory
                reason = 'V sign skipped' if victory else 'target skipped'
                notify(f'FOLLOW ENABLED — {reason}; retaining last safe goal: {exc}')
                next_plan = time.monotonic()+.5
                stop.wait(.03)
                continue
            for ident in range(1, 5):
                if bus.read(ident, 33, 1) != b'\x00':
                    raise ServoFault(f'ID{ident}: not position mode', ident)
            if check():
                break
            if not target_still_valid():
                continue
            if max(map(abs, arm.raw_deltas(end, previous))) > 2 or not all(torque):
                motion_guard.commanded(actual, previous, time.monotonic())
                for ident, goal in enumerate(end, 1):
                    if check():
                        return
                    active = True  # Partial writes must also be held on STOP/fault.
                    bus.position(ident, goal, speed=speed_raw, acceleration=acceleration)
                    if int.from_bytes(bus.read(ident, 42, 2), 'little') != goal:
                        raise ServoFault(f'ID{ident}: follow goal readback mismatch', ident)
                    motion_guard.goals[ident-1] = goal
                    if not stop.is_set() and not torque[ident-1]:
                        bus.write(ident, 40, (1,))
            if victory:
                victory_handled = True
                forward_goal = end
                travel = max(map(abs, arm.raw_deltas(actual, end)))
                forward_deadline = time.monotonic()+2+2*travel/speed_raw
            preview({**plan, 'tracking_surface': 'sphere' if elevated else 'table', 'tracking_target_mm': point,
                     'look_forward': victory,
                     'preferred_camera_target_distance_mm': distance,
                     'speed_deg_s': speed_deg_s, 'speed_raw': speed_raw, 'acceleration': acceleration})
            previous_status = None
            last_target = point
            last_distance = distance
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
