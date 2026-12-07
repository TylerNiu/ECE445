"""Latest-frame finger following; the serial worker owns every motor operation."""
import math
import threading
import time

from .direct_motion import SPEED_RAW, hold_direct
from .model import finite, IKError
from .planning import plan_desk_view, plan_look_forward, plan_sphere_min_travel, plan_table, plan_table_auto
from .safety import SafetyViolation
from .servo_bus import ServoFault
from .servo_routes import require_verified_route
from .motor_speed import DEFAULT_SPEED_DEG_S, speed_to_raw, DEFAULT_ACCELERATION, validate_acceleration

MIN_GESTURE_SPEED = 5.
MAX_GESTURE_SPEED = 150.
DEFAULT_GESTURE_SPEED = 50.
DEFAULT_SPHERE_DISTANCE = 160.
THUMB_STEPS = {'thumb_up': 20., 'thumb_down': -20.}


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
            gesture = ray.get('gesture')
            command = gesture == 'victory' or gesture in THUMB_STEPS
            point = None if command or ray['point_mm'] is None else finite(ray['point_mm'], 3)
            stamp, = finite((ray['captured_at'],), 1)
            kind = ray.get('surface', 'table')
            if self.stamp is not None and stamp <= self.stamp:
                return
            if (self.stamp is None or kind != self.kind or stamp-self.stamp > .5
                    or (point is None) != (self.point is None)
                    or (point is not None and math.dist(point, self.point) > 80)):
                self.point, self.first, self.count = point, stamp, 1
            else:
                if point is not None:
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
            self.gesture = gesture

    def read(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.stamp is None or not 0 <= now-self.stamp <= .5:
                raise ValueError('Finger absent or camera stale')
            command = self.gesture == 'victory' or self.gesture in THUMB_STEPS
            if not command and (self.count < 3 or self.stamp-self.first < .15):
                raise ValueError('Waiting for three confirmed finger frames')
            return self.point, self.stamp, self.gesture, self.kind


class GestureDistance:
    """Apply one confirmed thumb step and ramp the resulting distance."""
    ACCELERATION_MM_S2 = 220.

    def __init__(self, initial, floor_clearance):
        self.minimum = max(floor_clearance+.001, min(initial, 100.))
        self.maximum = max(initial, 500.)
        self.distance = initial
        self.target_distance = initial
        self.thumb_latched = False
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
        if label is None and self.count >= 2 and stamp-self.first >= .2:
            self.thumb_latched = False
        elif label in THUMB_STEPS and not self.thumb_latched and self.count >= 3 and stamp-self.first >= .3:
            self.thumb_latched = True
            self.target_distance = min(self.maximum, max(self.minimum, self.target_distance+THUMB_STEPS[label]))
        remaining = self.target_distance-self.distance
        if abs(remaining) < 1e-9:
            self.velocity = 0.
            return None
        desired = math.copysign(min(speed, math.sqrt(2*self.ACCELERATION_MM_S2*abs(remaining))), remaining)

        # Cap elapsed time so missed frames do not create a catch-up jump.
        elapsed = min(.15, gap)
        max_change = self.ACCELERATION_MM_S2*elapsed
        old_velocity = self.velocity
        self.velocity += max(-max_change, min(max_change, desired-self.velocity))
        change = (old_velocity+self.velocity)*elapsed/2
        updated = min(self.maximum, max(self.minimum, self.distance+change))
        if (self.target_distance-updated)*remaining <= 0:
            updated = self.target_distance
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
               gesture_speed=None, mode_changed=None, sphere_distance_edit=None):
    """Retarget without waiting for the previous move to finish.

    Every new goal certifies independent joint travel including existing goals.
    Missing/invalid detections retain the last certified motor goal. Following
    remains enabled and reacquires automatically; motor safety faults still stop.
    """
    desk_distance, sphere_distance, elevation, azimuth = finite(
        (settings['distance_mm'], settings.get('sphere_distance_mm', DEFAULT_SPHERE_DISTANCE),
         settings['elevation'], settings['azimuth']), 4)
    if min(desk_distance, sphere_distance) <= safety.floor_clearance or not 0 < elevation <= 90:
        raise ValueError('Use a positive distance above floor clearance and tilt in (0, 90].')
    planner = plan_table_auto if settings['auto_angles'] else plan_table
    mode = settings.get('mode', 'table')
    speed_deg_s = settings.get('speed_deg_s', DEFAULT_SPEED_DEG_S)
    speed_raw = speed_to_raw(speed_deg_s, arm.counts)
    active, fault = initially_active, None
    acceleration = validate_acceleration(settings.get("acceleration", DEFAULT_ACCELERATION))
    motion_guard = FollowMotionGuard(arm, safety, speed_raw)
    last_read = -math.inf
    last_target = None
    last_distance = None
    distances = {'table': GestureDistance(desk_distance, safety.floor_clearance),
                 'sphere': GestureDistance(sphere_distance, safety.floor_clearance)}
    last_sphere_edit = None
    next_plan = 0.
    rows = None
    previous_status = None
    transition_goal = None
    transition_mode = None
    transition_deadline = math.inf
    desk_pose = None
    mode_started_at = -math.inf
    victory_handled = False

    def notify(message):
        nonlocal previous_status
        if message != previous_status:
            (status or report)(message)
            previous_status = message

    def fresh():
        try:
            detection = target.read()
            return detection if detection[1] >= mode_started_at and detection[3] == mode else None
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

    def switch_mode(selected):
        nonlocal mode, last_target, next_plan, mode_started_at
        distances[mode].lost()
        mode = selected
        distances[mode].lost()
        last_target = None
        next_plan = 0.
        mode_started_at = time.monotonic()
        if mode_changed is not None:
            mode_changed(mode)

    def transition_rejected(destination, exc):
        if destination == 'sphere':
            switch_mode('sphere')
            notify(f'Sphere mode · holding the current pose: {exc}')
        else:
            notify(f'Sphere mode · could not return safely to the desk: {exc}')

    try:
        while not check():
            edit = sphere_distance_edit() if sphere_distance_edit is not None else None
            if edit is not None and edit is not last_sphere_edit:
                last_sphere_edit = edit
                edited_distance = edit[1]
                thumb_latched = distances['sphere'].thumb_latched
                distances['sphere'] = GestureDistance(edited_distance, safety.floor_clearance)
                distances['sphere'].thumb_latched = thumb_latched
                if mode == 'sphere':
                    next_plan = 0.
                if distance_changed is not None:
                    distance_changed('sphere', edited_distance, 'manual')
            if transition_goal is not None:
                raw = tuple(r['raw'] for r in rows)
                # Position regulation may settle a few counts short of the goal.
                if max(map(abs, arm.raw_deltas(raw, transition_goal))) <= 8:
                    transition_goal = None
                    switch_mode(transition_mode)
                    label = 'Desk' if mode == 'table' else 'Sphere'
                    notify(f'{label} view reached. Finger following resumed.')
                else:
                    if time.monotonic() >= transition_deadline:
                        raise ServoFault('V-sign transition did not reach the viewing pose')
                    stop.wait(.03)
                    continue
            gesture_distance = distances[mode]
            detection = fresh()
            if detection is None:
                gesture_distance.lost()
                notify('FOLLOW ENABLED — waiting for finger; retaining last safe motor target.')
                stop.wait(.03)
                continue
            point, stamp, gesture, _ = detection
            victory = gesture == 'victory'
            thumb = gesture in THUMB_STEPS
            if point is None and not (victory or thumb):
                gesture_distance.lost()
                victory_handled = False
                notify('FOLLOW ENABLED — fingertip ray misses the selected surface.')
                stop.wait(.03)
                continue
            speed = gesture_speed() if gesture_speed is not None else DEFAULT_GESTURE_SPEED
            new_distance = gesture_distance.update(gesture, stamp, speed)
            if victory:
                if victory_handled or not gesture_distance.victory_confirmed():
                    stop.wait(.03)
                    continue
                victory_handled = True
            else:
                victory_handled = False
            if new_distance is not None:
                next_plan = 0.
                if distance_changed is not None:
                    distance_changed(mode, new_distance, gesture)
            if thumb:
                # Keep the last pointing target rather than the folded fingertip.
                point = last_target
                if point is None:
                    stop.wait(.03)
                    continue
            if previous_status and 'waiting for finger' in previous_status:
                notify('FOLLOW ENABLED — finger reacquired; updating automatically.')
            elevated = mode == 'sphere'
            preferred = gesture_distance.distance
            if not victory and (time.monotonic() < next_plan
                                or (last_target is not None and preferred == last_distance
                                    and math.dist(point, last_target) < 3)):
                stop.wait(.03)
                continue
            start = tuple(r['raw'] for r in rows)
            destination = ('table' if elevated else 'sphere') if victory else None

            def target_still_valid():
                detection = fresh()
                if detection is None:
                    return False
                latest, _, latest_gesture, _ = detection
                if victory or thumb:
                    return latest_gesture == gesture
                return (latest_gesture != 'victory' and latest_gesture not in THUMB_STEPS and latest is not None
                        and math.dist(latest, point) <= 10)

            def planning_check():
                if check():
                    return True
                if not target_still_valid():
                    raise TrackingUnavailable()
                return False

            def solve(candidate_distance):
                if elevated:
                    return plan_sphere_min_travel(arm, safety, start, point, azimuth,
                                                  distance_mm=candidate_distance, auto_angles=settings['auto_angles'],
                                                  cancelled=planning_check, previous_raw=motion_guard.goals)
                return planner(arm, safety, start, point[:2], elevation, azimuth,
                               distance_mm=candidate_distance, independent=True, cancelled=planning_check)

            try:
                if destination == 'sphere':
                    desk_pose = desk_pose or start
                    plan = plan_look_forward(arm, safety, start, planning_check)
                elif destination == 'table':
                    plan = plan_desk_view(arm, safety, start, motion_guard.goals or start, desk_pose,
                                          settings.get('table_radius_mm', math.inf), planning_check)
                else:
                    plan = plan_follow_distance(arm, safety, point, preferred, solve, planning_check)
            except TrackingUnavailable:
                continue
            except (IKError, SafetyViolation) as exc:
                if check():
                    break
                if victory:
                    transition_rejected(destination, exc)
                    continue
                notify(f'FOLLOW ENABLED — target skipped; retaining last safe goal: {exc}')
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
                if victory:
                    transition_rejected(destination, exc)
                    continue
                notify(f'FOLLOW ENABLED — target skipped; retaining last safe goal: {exc}')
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
                transition_goal = end
                transition_mode = destination
                travel = max(map(abs, arm.raw_deltas(actual, end)))
                transition_deadline = time.monotonic()+2+2*travel/speed_raw
            elif mode == 'table':
                desk_pose = end
            preview({**plan, 'tracking_surface': 'sphere' if elevated else 'table', 'tracking_target_mm': point,
                     'look_forward': destination == 'sphere', 'transition_mode': destination,
                     'preferred_camera_target_distance_mm': preferred,
                     'speed_deg_s': speed_deg_s, 'speed_raw': speed_raw, 'acceleration': acceleration})
            previous_status = None
            last_target = point
            last_distance = preferred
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
