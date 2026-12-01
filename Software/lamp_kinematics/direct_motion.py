"""Direct IK targets with user-selected continuous temperature/load delays."""
import json
import time

from .motion import MAX_LOAD, MAX_TEMP_C, POSITION_TOLERANCE_RAW, completion_result
from .servo_bus import ServoFault
from .servo_routes import require_verified_route
from .motor_speed import DEFAULT_SPEED_DEG_S, MAX_SPEED_RAW, speed_to_raw, DEFAULT_ACCELERATION, validate_acceleration

SPEED_DEG_S = DEFAULT_SPEED_DEG_S
SPEED_RAW = speed_to_raw(SPEED_DEG_S)
TEMPERATURE_SECONDS = 5.
LOAD_SECONDS = 1.5


def check_command_envelope(start, end, actual, allowance=8, arm=None):
    """Reject travel away from the commanded interval, including held joints."""
    if arm is not None:
        start, end, actual = (arm.continuous_raw(v) for v in (start, end, actual))
    for ident, (a, b, value) in enumerate(zip(start, end, actual), 1):
        if not min(a, b)-allowance <= value <= max(a, b)+allowance:
            raise ServoFault(f'ID{ident}: movement outside commanded range '
                             f'(start={a}, goal={b}, actual={value}); stopping', ident)


class HealthMonitor:
    def __init__(self):
        self.since = {}

    def check(self, ident, f, now=None):
        now = time.monotonic() if now is None else now
        if not 10 <= f['voltage'] <= 13:
            raise ServoFault(f"ID{ident}: supply voltage {f['voltage']} V", ident,
                             inhibit_writes=True, feedback=dict(f))
        for name, limit, seconds in (('temperature', MAX_TEMP_C, TEMPERATURE_SECONDS),
                                      ('load', MAX_LOAD, LOAD_SECONDS)):
            key = (ident, name)
            if f[name] < limit:
                self.since.pop(key, None)
                continue
            self.since.setdefault(key, now)
            elapsed = now-self.since[key]
            if elapsed >= seconds:
                raise ServoFault(f"ID{ident}: {name}={f[name]} continuously above {limit} "
                                 f"for {elapsed:.2f}s (limit {seconds:g}s)", ident,
                                 inhibit_writes=True, feedback=dict(f))

    def read(self, bus, arm, enforce_limits=True):
        # Packet errors and the servo's own error flags are never suppressed.
        rows = [bus.feedback(i) for i in range(1, 5)]
        arm.raw_to_angles([r['raw'] for r in rows], enforce_limits=enforce_limits)
        now = time.monotonic()
        for ident, f in enumerate(rows, 1):
            self.check(ident, f, now)
        return rows


def hold_direct(bus, arm, monitor, skip_ids=()):
    results = []
    for ident in range(1, 5):
        try:
            if ident in skip_ids:
                raise ServoFault('fault latched; goal not rewritten')
            f = bus.feedback(ident)
            monitor.check(ident, f)
            if not arm.raw_in_limits(ident, f['raw']):
                raise ServoFault('position outside joint limits')
            bus.position(ident, f['raw'])
            if int.from_bytes(bus.read(ident, 42, 2), 'little') != f['raw']:
                raise ServoFault('hold goal readback mismatch', ident)
            results.append(f'ID{ident} hold acknowledged')
        except Exception as exc:
            results.append(f'ID{ident} HOLD UNCONFIRMED: {exc}')
    return '; '.join(results)


def execute_direct(bus, arm, plan, stop, report, telemetry, safety, monitor, speed_raw=SPEED_RAW, *, acceleration=DEFAULT_ACCELERATION):
    validate_acceleration(acceleration)
    if not isinstance(speed_raw, int) or not 1 <= speed_raw <= MAX_SPEED_RAW:
        raise ValueError('Invalid supervised movement speed')
    if stop.is_set():
        return
    rows = monitor.read(bus, arm)
    start = tuple(r['raw'] for r in rows)
    end = tuple(plan['end'])
    if max(map(abs, arm.raw_deltas(start, plan['start']))) > 2:
        raise ServoFault('Arm moved since preview; calculate again')
    if max(map(abs, arm.raw_deltas(start, end))) <= POSITION_TOLERANCE_RAW:
        return {'status': 'already_at_goal'}
    torque = [bus.read(i, 40, 1)[0] for i in range(1, 5)]
    previous = [int.from_bytes(bus.read(i, 42, 2), 'little') if torque[i-1] else start[i-1]
                for i in range(1, 5)]
    # Full independent joint travel, including old goals, must be safe before
    # any direct goal is sent. This does not assume synchronized motor motion.
    safety.validate_raw_transition(start, previous, end)
    require_verified_route(arm, start, previous, check_target_margin=False)
    require_verified_route(arm, start, end)
    for ident in range(1, 5):
        if bus.read(ident, 33, 1) != b'\x00':
            raise ServoFault(f'ID{ident}: not position mode')
    rows = monitor.read(bus, arm)
    actual = tuple(r['raw'] for r in rows)
    if max(map(abs, arm.raw_deltas(actual, start))) > 2:
        raise ServoFault('Arm moved during safety checks; calculate again')
    safety.validate_raw_transition(actual, previous, end)
    start_c, end_c = arm.continuous_raw(start), arm.continuous_raw(end)
    nominal = max(map(abs, arm.raw_deltas(end, start)))/speed_raw
    report('command '+json.dumps({'start_raw': start, 'goal_raw': end, 'speed_raw': speed_raw, 'acceleration': acceleration}))
    started, retain = False, False
    fault = None
    try:
        for ident, goal in enumerate(end, 1):
            if stop.is_set():
                return
            started = True
            bus.position(ident, goal, speed=speed_raw, acceleration=acceleration)
            if int.from_bytes(bus.read(ident, 42, 2), 'little') != goal:
                raise ServoFault(f'ID{ident}: goal readback does not match commanded position', ident)
            if not stop.is_set() and not torque[ident-1]:
                bus.write(ident, 40, (1,))
        report(f'RUNNING at {speed_raw*360/arm.counts:.2f}°/s. Temperature: 55°C for 5s; load: 600/1000 for 1.5s. Motion envelope monitored.')
        began = last_report = time.monotonic()
        stable_raw, stable_since, reached = actual, began, 0
        total = sum((e-s)**2 for e, s in zip(end_c, start_c)) or 1
        while not stop.is_set():
            rows = monitor.read(bus, arm)
            actual = tuple(r['raw'] for r in rows)
            telemetry(rows)
            check_command_envelope(start, end, actual, arm=arm)
            safety.validate_raw_transition(actual, end, end)
            now = time.monotonic()
            if max(map(abs, arm.raw_deltas(actual, stable_raw))) > 2:
                stable_raw, stable_since = actual, now
            error = max(map(abs, arm.raw_deltas(actual, end)))
            reached = reached+1 if error <= POSITION_TOLERANCE_RAW else 0
            if now-last_report >= .25:
                progress = sum((a-s)*(e-s) for a, s, e in zip(arm.continuous_raw(actual), start_c, end_c))/total
                report('feedback '+json.dumps({'raw': actual, 'goals': end, 'target_raw': end,
                       'load': [r['load'] for r in rows], 'temperature_C': [r['temperature'] for r in rows],
                       'voltage_V': [r['voltage'] for r in rows],
                       'measured_progress_percent': max(0, min(100, 100*progress)),
                       'commanded_progress_percent': 100,
                       'remaining_estimate_s': max(0, nominal-(now-began))}))
                last_report = now
            if reached >= 5 or (now-began >= nominal+1 and now-stable_since >= 1):
                result = completion_result(arm, actual, end)
                status = 'completed' if reached >= 5 else 'settled_offset'
                report('result '+json.dumps(result))
                report('Goal reached; retaining position commands.' if status == 'completed' else
                       f'Motors settled short of the requested angles: errors {result["error_raw"]} counts. '
                       'Position commands remain active; health monitoring continues.')
                retain = True
                return {'status': status, **result}
            stop.wait(.05)
    except Exception as exc:
        fault = exc
        raise
    finally:
        if started and (not retain or stop.is_set()):
            stop.set()
            skip = (fault.ident,) if isinstance(fault, ServoFault) and fault.inhibit_writes and fault.ident else ()
            held = hold_direct(bus, arm, monitor, skip)
            report(held)
            if 'HOLD UNCONFIRMED' in held:
                raise ServoFault(f'{fault or "Stopped"}. {held}', getattr(fault, 'ident', None),
                                 error_code=getattr(fault, 'error_code', None),
                                 inhibit_writes=getattr(fault, 'inhibit_writes', False),
                                 feedback=getattr(fault, 'feedback', None))
