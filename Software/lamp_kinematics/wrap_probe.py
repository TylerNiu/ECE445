"""Single-joint, bounded experiment; never enables general wrapped execution."""
import json
import time

from .motion import completion_result
from .servo_bus import ServoFault
from .servo_routes import probe_block_reason

PROBE_ID = 2
PROBE_COUNTS = 12
PROBE_SPEED = 10


def ensure_probe_allowed():
    reason = probe_block_reason()
    if reason:
        raise ServoFault(reason, PROBE_ID)


def preview_probe(arm, safety, raw):
    ensure_probe_allowed()
    arm.raw_to_angles(raw)
    start = tuple(raw)
    count = start[PROBE_ID-1]
    if 1 <= count <= 8:
        sign = -1
    elif 4088 <= count <= 4094:
        sign = 1
    else:
        raise ValueError('Support the arm, Free ID2, and manually position it near raw 4–8 '
                         '(or 4088–4094 for the reverse test), then hold it still and Preview.')
    end = list(start); end[PROBE_ID-1] = (count+sign*PROBE_COUNTS) % 4096
    safety.validate_raw_transition(start, start, end)
    return {'start': start, 'end': tuple(end), 'id': PROBE_ID, 'direction': sign,
            'distance_deg': PROBE_COUNTS*360/arm.counts, 'speed_raw': PROBE_SPEED}


def run_probe(bus, arm, safety, monitor, plan, stop, report, telemetry):
    """Explicit probe is the sole bypass of the unverified-route refusal.

    It does not write operating modes, EPROM, or goals/torque for other joints.
    No learned result is used to authorize ordinary wrapped moves.
    """
    ensure_probe_allowed()
    if stop.is_set():
        return {'status': 'stopped', 'trace': []}
    rows = monitor.read(bus, arm)
    actual = tuple(r['raw'] for r in rows)
    if max(map(abs, arm.raw_deltas(actual, plan['start']))) > 2:
        raise ValueError('Arm moved since probe preview; preview again')
    checked = preview_probe(arm, safety, actual)
    # Revalidate the exact saved goal rather than extending a stale preview.
    end = tuple(plan['end'])
    if plan['id'] != PROBE_ID or max(map(abs, arm.raw_deltas(end, checked['end']))) > 2:
        raise ValueError('Invalid or stale crossing probe')
    if abs(arm.raw_deltas(end, actual)[1]) > PROBE_COUNTS+2:
        raise ValueError('Probe exceeds the small crossing cap')
    if bus.read(PROBE_ID, 33, 1) != b'\x00':
        raise ServoFault('ID2 must remain in position mode; no mode change was made', PROBE_ID)
    hardware = {'mode': 0, 'angle_limits_bytes': list(bus.read(PROBE_ID, 9, 4)),
                'phase': bus.read(PROBE_ID, 18, 1)[0]}
    previous_torque = bus.read(PROBE_ID, 40, 1)[0]
    # Check stored goals of every already-powered joint before changing one.
    old_goals = [int.from_bytes(bus.read(i, 42, 2), 'little') if bus.read(i, 40, 1)[0] else actual[i-1]
                 for i in range(1, 5)]
    offsets = arm.raw_deltas(old_goals, actual)
    bad = [i+1 for i, delta in enumerate(offsets) if abs(delta) > (3 if i == 1 else 8)]
    if bad:
        raise ValueError(f'Powered goals differ from the actual pose on IDs {bad}; offsets {offsets}. '
                         'Click Hold current pose in this panel, then Preview again.')
    fresh = monitor.read(bus, arm)
    current = tuple(r['raw'] for r in fresh)
    if max(map(abs, arm.raw_deltas(current, actual))) > 2:
        raise ValueError('Arm moved during probe checks; preview again')
    safety.validate_raw_transition(current, old_goals, end)
    began = time.monotonic()
    trace, status, reason, started = [], 'inconclusive', 'Timed out without confirming a crossing', False
    try:
        if stop.is_set():
            return {'status': 'stopped', 'trace': []}
        started = True
        bus.position(PROBE_ID, end[1], speed=PROBE_SPEED)
        if int.from_bytes(bus.read(PROBE_ID, 42, 2), 'little') != end[1]:
            raise ServoFault('ID2 probe goal readback mismatch', PROBE_ID)
        if not previous_torque and not stop.is_set():
            bus.write(PROBE_ID, 40, (1,))
        report('Crossing probe RUNNING: ID2 only, about 1 degree at 0.9 degrees/s. STOP remains active.')
        last_report = began-1
        while not stop.is_set():
            rows = monitor.read(bus, arm)
            current = tuple(r['raw'] for r in rows)
            telemetry(rows)
            elapsed = time.monotonic()-began
            delta = arm.raw_deltas(current, actual)
            progress = delta[1]*plan['direction']
            trace.append({'elapsed_s': elapsed, 'raw': current, 'directed_progress_counts': progress})
            if any(abs(delta[i]) > 5 for i in (0, 2, 3)):
                status, reason = 'stopped_other_joint_moved', 'Another joint changed more than five counts'
                break
            if progress < -2:
                status, reason = 'wrong_direction', 'ID2 moved away from the short crossing path; stopped'
                break
            if progress > PROBE_COUNTS+2:
                status, reason = 'overshoot', 'ID2 exceeded the small probe travel; stopped'
                break
            safety.validate_raw_transition(current, end, end)
            if time.monotonic()-last_report >= .25:
                report(f'Probe: ID2 raw {current[1]}, short-path progress {progress:.1f}/{PROBE_COUNTS} counts')
                last_report = time.monotonic()
            crossed = (actual[1] < 16 and current[1] > 4080) or (actual[1] > 4080 and current[1] < 16)
            if crossed and abs(arm.raw_deltas(current, end)[1]) <= 2:
                status, reason = 'short_path_confirmed', 'Short crossing observed; ordinary wrapped motion is still locked'
                break
            if elapsed > PROBE_COUNTS/PROBE_SPEED+5:
                break
            stop.wait(.02)
        if stop.is_set():
            status, reason = 'stopped', 'Operator STOP'
    finally:
        if started:
            stop.set()
            # Hold ID2 at fresh feedback only. Other joints are never commanded.
            held = bus.feedback(PROBE_ID)
            monitor.check(PROBE_ID, held)
            if not arm.raw_in_limits(PROBE_ID, held['raw']):
                raise ServoFault('ID2 probe hold unconfirmed: feedback outside joint limits', PROBE_ID)
            bus.position(PROBE_ID, held['raw'], speed=PROBE_SPEED)
            if int.from_bytes(bus.read(PROBE_ID, 42, 2), 'little') != held['raw']:
                raise ServoFault('ID2 probe hold readback unconfirmed', PROBE_ID)
            report('ID2 probe hold acknowledged. No other motor was commanded.')
    return {'status': status, 'reason': reason, 'hardware': hardware, 'plan': plan, 'trace': trace}
