"""Explicit supported/free ID2 encoder calibration with recoverable bookkeeping."""
from dataclasses import replace
from datetime import datetime
import json
from pathlib import Path
import time
import uuid

from .model import Arm
from .servo_bus import ServoFault


class EncoderCenterUncertain(ServoFault):
    pass


def decode_offset(value):
    if not 0 <= value <= 8191:
        raise ValueError('Invalid servo offset encoding')
    magnitude = (value & 2047) | ((value & 4096) >> 1)
    return -magnitude if value & 2048 else magnitude


def encode_offset(value):
    if not isinstance(value, int) or abs(value) > 4095:
        raise ValueError('Offset exceeds the documented +/-4095 range')
    magnitude = abs(value)
    return (magnitude & 2047) | ((magnitude & 2048) << 1) | (2048 if value < 0 else 0)


def shifted_model(arm, old_zero):
    if not isinstance(old_zero, int) or not 0 <= old_zero <= 4095:
        raise ValueError('Expected the old raw location of the new encoder zero')
    delta = (-old_zero) % 4096
    if arm.home[1]+delta >= 4096:
        delta -= 4096
    home, low, high = list(arm.home), list(arm.low), list(arm.high)
    for values in (home, low, high): values[1] += delta
    if not 3 <= low[1] <= home[1] <= high[1] <= 4092:
        raise ValueError('Requested encoder zero is inside/too close to the allowed range; adjust the range/zero first')
    return replace(arm, home=tuple(home), low=tuple(low), high=tuple(high), hardware_verified=False), delta


def shift_id2_zero(bus, arm, monitor, old_zero, path=None, pause=time.sleep):
    """Place raw zero at old_zero, preserving physical HOME and joint limits.

    A native current-position calibration establishes offset polarity while FREE;
    the final persistent offset implements the exact requested coordinate shift.
    No operating mode or other joint is written, and torque is never enabled.
    """
    path = Path(path) if path else Path(__file__).resolve().parents[1]/'config/arm.json'
    pending = path.parent/'encoder-center-pending.json'
    if pending.exists() or Arm.load(path) != arm:
        raise ValueError('Resolve pending calibration/configuration changes first')
    candidate, delta = shifted_model(arm, old_zero)
    if bus.read(2, 33, 1) != b'\x00' or bus.read(2, 40, 1) != b'\x00':
        raise ValueError('ID2 must be supported and FREE in position mode; nothing was changed')
    samples = []
    for _ in range(6):
        rows = monitor.read(bus, arm, enforce_limits=False)
        samples.append(tuple(r['raw'] for r in rows)); pause(.05)
    lifted = [arm.continuous_raw(r) for r in samples]
    if any(max(s[i] for s in lifted)-min(s[i] for s in lifted) > 2 for i in range(4)):
        raise ValueError('Arm moved during preparation; keep it supported and stationary')
    raw_before = samples[-1]
    old_offset_bytes = bus.read(2, 31, 2)
    old_offset = decode_offset(int.from_bytes(old_offset_bytes, 'little'))
    old_lock = bus.read(2, 55, 1)
    if old_lock not in (b'\x00', b'\x01'):
        raise ValueError('Unexpected EEPROM lock state')
    original = path.read_text(encoding='utf-8')
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    history = path.parent/'history'; history.mkdir(parents=True, exist_ok=True)
    backup = history/f'arm-before-encoder-zero-{stamp}.json'
    backup.write_text(original, encoding='utf-8')
    record = {'status': 'prepared', 'joint_id': 2, 'old_zero_location': old_zero, 'shift_counts': delta,
              'raw_before': raw_before, 'old_home_raw': arm.home, 'new_home_raw': candidate.home,
              'old_offset_bytes': list(old_offset_bytes), 'old_lock': list(old_lock), 'backup': str(backup)}
    data = json.loads(original)
    data.update(joint_home_raw=list(candidate.home), joint_safe_min_raw=list(candidate.low),
                joint_safe_max_raw=list(candidate.high), hardware_verified=False,
                joint_limit_coordinates='continuous_raw_centered_on_home', last_encoder_reindex=record)
    temp = path.with_name(f'.arm-encoder-zero-{uuid.uuid4().hex}.tmp')
    temp.write_text(json.dumps(data, indent=2)+'\n', encoding='utf-8')
    pending.write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
    changed = committed = False
    def write_offset(encoded):
        bus.write(2, 55, (0,))
        bus.write(2, 31, encoded)
        bus.write(2, 55, old_lock)
        if bus.read(2, 31, 2) != bytes(encoded) or bus.read(2, 55, 1) != old_lock:
            raise ValueError('Persistent offset/lock readback mismatch')
    try:
        if bus.read(2, 40, 1) != b'\x00':
            raise ValueError('ID2 is no longer FREE; nothing was changed')
        changed = True
        bus.write(2, 40, (128,))
        bus.write(2, 40, (0,))
        pause(.05)
        centered = bus.feedback(2); monitor.check(2, centered)
        if abs(centered['raw']-2048) > 2:
            raise ValueError('Native center calibration did not report 2048')
        center_offset = decode_offset(int.from_bytes(bus.read(2, 31, 2), 'little'))
        observed = (center_offset-old_offset+2048) % 4096-2048
        expected = (centered['raw']-raw_before[1]+2048) % 4096-2048
        if abs(expected) < 32:
            raise ValueError('Offset polarity cannot be established at this position; original offset will be restored')
        if abs(observed-expected) <= 2:
            polarity = 1
        elif abs(observed+expected) <= 2:
            polarity = -1
        else:
            raise ValueError('Unexpected native offset calibration convention')
        final_offset = (old_offset+polarity*delta+2048) % 4096-2048
        final_bytes = encode_offset(final_offset).to_bytes(2, 'little')
        write_offset(final_bytes)
        pause(.05)
        after = bus.feedback(2); monitor.check(2, after)
        expected_raw = (raw_before[1]+delta) % 4096
        error = (after['raw']-expected_raw+2048) % 4096-2048
        if abs(error) > 3 or bus.read(2, 40, 1) != b'\x00':
            raise ValueError('Final encoder shift/free-state verification failed')
        bus.position(2, after['raw'], speed=10)  # Prime CURRENT goal while FREE.
        bus.write(2, 40, (0,))  # This firmware may auto-enable on a goal write.
        if int.from_bytes(bus.read(2, 42, 2), 'little') != after['raw']:
            raise ValueError('Current-position goal verification failed')
        if bus.read(2, 40, 1) != b'\x00':
            raise ValueError('ID2 did not remain FREE after priming the current goal')
        record.update(status='completed', raw_after=after['raw'], new_offset_bytes=list(final_bytes),
                      observed_offset_polarity=polarity, expected_raw_after=expected_raw, torque_enabled=False,
                      safe_min_raw=candidate.low, safe_max_raw=candidate.high)
        temp.write_text(json.dumps(data, indent=2)+'\n', encoding='utf-8'); temp.replace(path)
        committed = True
        pending.replace(history/f'encoder-zero-{stamp}.json')
        return candidate, record
    except Exception as exc:
        if changed and not committed:
            try:
                bus.write(2, 40, (0,))
                write_offset(old_offset_bytes)
                restored = bus.feedback(2)
                if abs((restored['raw']-raw_before[1]+2048) % 4096-2048) > 4:
                    raise ValueError('Restored position differs from pre-calibration reading')
                bus.position(2, restored['raw'], speed=10)
                bus.write(2, 40, (0,))
                if bus.read(2, 40, 1) != b'\x00':
                    raise ValueError('Rollback FREE-state verification failed')
                record.update(status='rolled_back', error=str(exc))
                pending.replace(history/f'encoder-zero-rolled-back-{stamp}.json')
                raise ValueError('Encoder change failed; original offset and mapping restored: '+str(exc)) from exc
            except ValueError as rollback:
                if record.get('status') == 'rolled_back': raise
                record['rollback_error'] = str(rollback)
            except Exception as rollback:
                record['rollback_error'] = str(rollback)
        if changed:
            record.update(status='uncertain', error=str(exc))
            pending.write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
            raise EncoderCenterUncertain('Encoder state uncertain; motor use disabled until recovery. '
                                         f'Journal: {pending}', 2, inhibit_writes=True) from exc
        pending.unlink(missing_ok=True)
        raise
    finally:
        temp.unlink(missing_ok=True)


def centered_model(arm, raw, new_current=2048):
    delta = round(new_current-arm.continuous_raw(raw)[1])
    home, low, high = list(arm.home), list(arm.low), list(arm.high)
    for values in (home, low, high): values[1] += delta
    if not 16 <= low[1] < home[1] < high[1] <= 4079:
        raise ValueError('Move ID2 nearer the middle of its safe joint range before recentering')
    return replace(arm, home=tuple(home), low=tuple(low), high=tuple(high), hardware_verified=False)


def center_id2(bus, arm, monitor, stop, path=None, pause=time.sleep):
    """No torque enable or mode changes. The operator must support FREE ID2."""
    path = Path(path) if path else Path(__file__).resolve().parents[1]/'config/arm.json'
    pending = path.parent/'encoder-center-pending.json'
    if pending.exists():
        raise ValueError('An unresolved encoder calibration journal exists; recover it before continuing')
    if Arm.load(path) != arm:
        raise ValueError('Arm configuration changed; restart before encoder centering')
    if bus.read(2, 33, 1) != b'\x00':
        raise ValueError('ID2 must be in position mode; nothing was changed')
    if bus.read(2, 40, 1) != b'\x00':
        raise ValueError('Support the arm and Free ID2 before recentering; nothing was changed')
    samples = []
    for _ in range(6):
        if stop.is_set():
            raise ValueError('Encoder centering cancelled before hardware calibration')
        rows = monitor.read(bus, arm, enforce_limits=False)
        samples.append(tuple(r['raw'] for r in rows))
        pause(.1)
    lifted = [arm.continuous_raw(r) for r in samples]
    if any(max(v[i] for v in lifted)-min(v[i] for v in lifted) > 2 for i in range(4)):
        raise ValueError('Arm moved; keep it supported and stationary, then retry')
    raw = samples[-1]
    if abs(arm.raw_to_angles(raw, enforce_limits=False)[1]-arm.home_angles[1]) > 10:
        raise ValueError('Place ID2 within 10 degrees of upright HOME before recentering')
    candidate = centered_model(arm, raw)
    original = path.read_text(encoding='utf-8')
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    history = path.parent/'history'; history.mkdir(parents=True, exist_ok=True)
    backup = history/f'arm-before-encoder-center-{stamp}.json'
    backup.write_text(original, encoding='utf-8')
    record = {'status': 'prepared', 'joint_id': 2, 'raw_before': raw, 'old_home_raw': arm.home,
              'proposed_home_raw': candidate.home, 'old_offset_bytes': list(bus.read(2, 31, 2)),
              'backup': str(backup), 'recorded_at': datetime.now().astimezone().isoformat()}
    data = json.loads(original)
    def new_data(model):
        return {**data, 'joint_home_raw': list(model.home), 'joint_safe_min_raw': list(model.low),
                'joint_safe_max_raw': list(model.high), 'hardware_verified': False,
                'joint_limit_coordinates': 'continuous_raw_centered_on_home', 'last_encoder_center': record}
    temp = path.with_name(f'.arm-encoder-center-{uuid.uuid4().hex}.tmp')
    # Verify disk preparation before touching the servo. A pending journal blocks
    # future startup if hardware and software cannot be committed consistently.
    temp.write_text(json.dumps(new_data(candidate), indent=2)+'\n', encoding='utf-8')
    pending.write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
    changed = False
    try:
        if stop.is_set():
            raise ValueError('Encoder centering cancelled before hardware calibration')
        if bus.read(2, 40, 1) != b'\x00':
            raise ValueError('ID2 is no longer FREE; nothing was changed')
        changed = True  # A lost acknowledgement is still an uncertain write.
        bus.write(2, 40, (128,))  # Vendor's current-position-to-2048 calibration.
        bus.write(2, 40, (0,))    # Explicitly retain FREE; never enable torque.
        pause(.1)
        after = bus.feedback(2); monitor.check(2, after)
        if abs(after['raw']-2048) > 2 or bus.read(2, 40, 1) != b'\x00':
            raise ValueError('Encoder center/free-state verification failed')
        candidate = centered_model(arm, raw, after['raw'])
        # Clear the old coordinate's stored goal while torque remains OFF.
        bus.position(2, after['raw'], speed=10)
        bus.write(2, 40, (0,))
        if int.from_bytes(bus.read(2, 42, 2), 'little') != after['raw']:
            raise ValueError('New current-position goal readback failed')
        if bus.read(2, 40, 1) != b'\x00':
            raise ValueError('ID2 did not remain FREE after priming its goal')
        record.update(status='completed', raw_after=after['raw'], new_home_raw=candidate.home,
                      new_offset_bytes=list(bus.read(2, 31, 2)),
                      safe_min_raw=candidate.low, safe_max_raw=candidate.high,
                      torque_enabled=False)
        temp.write_text(json.dumps(new_data(candidate), indent=2)+'\n', encoding='utf-8')
        temp.replace(path)
        pending.replace(history/f'encoder-center-{stamp}.json')
        updated_raw = list(raw); updated_raw[1] = after['raw']
        return candidate, {'raw': updated_raw, 'backup': str(backup), 'new_home_raw': candidate.home,
                           'raw_interval': [candidate.low[1], candidate.high[1]], 'joint_id': 2}
    except Exception as exc:
        if changed:
            record.update(status='uncertain', error=str(exc))
            pending.write_text(json.dumps(record, indent=2)+'\n', encoding='utf-8')
            raise EncoderCenterUncertain('Encoder calibration incomplete; motor commands disabled. '
                                         f'Keep ID2 supported. Recovery journal: {pending}. {exc}', 2,
                                         inhibit_writes=True) from exc
        pending.unlink(missing_ok=True)
        raise
    finally:
        temp.unlink(missing_ok=True)
