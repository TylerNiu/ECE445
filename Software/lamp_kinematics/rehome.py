"""Software HOME realignment; preserves angular limits and backs up config."""
from dataclasses import replace
from contextlib import contextmanager
from datetime import datetime
import json
from pathlib import Path
import uuid


REHOME_PENDING = Path(__file__).resolve().parents[1]/'config'/'rehome-limits-pending.json'
FIRMWARE_HOME_RAW = (2048, 2085, None, None)


def firmware_home_readings(raw, selected):
    return tuple(reference if use and reference is not None else value
                 for value, use, reference in zip(raw, selected, FIRMWARE_HOME_RAW))


def firmware_home_limits(candidate, selected):
    limits = {}
    for ident, (lo, hi, use) in enumerate(zip(candidate.low, candidate.high, selected), 1):
        if not use:
            continue
        if not 0 <= lo < hi < candidate.counts:
            raise ValueError(f'ID{ident}: HOME shifts the limits to {lo}..{hi}, across encoder zero. '
                             'Reindex the encoder before saving this HOME range.')
        limits[ident] = int(lo), int(hi)
    return limits


@contextmanager
def sync_home_limits(bus, limits, pending=REHOME_PENDING, cancelled=lambda: False, *, encoder_shift=None):
    """Program selected position-mode servos while free, with verified rollback."""
    pending = Path(pending)
    from .encoder_center import decode_offset, encode_offset

    original, changes, offsets = {}, {}, {}
    for ident, (lo, hi) in limits.items():
        if bus.read(ident, 33, 1) != b'\x00':
            raise ValueError(f'ID{ident}: position mode is required to save HOME')
        old = bus.read(ident, 9, 4)
        new = lo.to_bytes(2, 'little') + hi.to_bytes(2, 'little')
        before, after = (encoder_shift or {}).get(ident, (0, 0))
        if before != after:
            old_offset = bus.read(ident, 31, 2)
            native = decode_offset(int.from_bytes(old_offset, 'little'))
            shifted = (native - (after-before) + 2048) % 4096 - 2048
            offsets[ident] = (old_offset, encode_offset(shifted).to_bytes(2, 'little'), before, after)
        if old != new or ident in offsets:
            if bus.read(ident, 40, 1) != b'\x00':
                raise ValueError(f'ID{ident}: support the arm and Free the joint before saving HOME')
            lock = bus.read(ident, 55, 1)
            if lock not in (b'\x00', b'\x01'):
                raise ValueError(f'ID{ident}: unexpected EEPROM lock value')
            original[ident] = old, lock
            changes[ident] = new
    if not changes:
        yield
        return

    def write_limits(ident, values, lock, offset=None):
        if bus.read(ident, 40, 1) != b'\x00':
            raise ValueError(f'ID{ident}: joint is no longer free')
        bus.write(ident, 55, b'\x00')
        try:
            if offset is not None:
                bus.write(ident, 31, offset)
            bus.write(ident, 9, values)
        finally:
            bus.write(ident, 55, lock)
        if bus.read(ident, 9, 4) != values or bus.read(ident, 55, 1) != lock:
            raise ValueError(f'ID{ident}: firmware limits or EEPROM lock failed readback')
        if offset is not None and bus.read(ident, 31, 2) != offset:
            raise ValueError(f'ID{ident}: encoder offset failed readback')
        if bus.read(ident, 40, 1) != b'\x00':
            raise ValueError(f'ID{ident}: torque state changed while saving limits')

    journal = {ident: {'previous': list(old), 'lock': list(lock), 'new': list(changes[ident])}
               for ident, (old, lock) in original.items()}
    for ident, (old_offset, new_offset, before, after) in offsets.items():
        journal[ident].update(previous_offset=list(old_offset), new_offset=list(new_offset),
                              raw_before=before, expected_raw=after)
    with pending.open('x', encoding='utf-8') as file:
        json.dump(journal, file, indent=2)
    attempted = []
    try:
        for ident, new in changes.items():
            if cancelled():
                raise ValueError('HOME save cancelled')
            offset = offsets.get(ident)
            if offset and abs((bus.feedback(ident)['raw']-offset[2]+2048) % 4096-2048) > 2:
                raise ValueError(f'ID{ident}: joint moved after HOME capture')
            attempted.append(ident)
            write_limits(ident, new, b'\x01', offset[1] if offset else None)
            if offset and abs(bus.feedback(ident)['raw']-offset[3]) > 2:
                raise ValueError(f'ID{ident}: encoder did not report the expected HOME reference')
        if cancelled():
            raise ValueError('HOME save cancelled')
        yield
    except Exception as error:
        failed = []
        for ident in reversed(attempted):
            try:
                offset = offsets.get(ident)
                write_limits(ident, *original[ident], offset[0] if offset else None)
            except Exception as rollback_error:
                failed.append(f'ID{ident}: {rollback_error}')
        if failed:
            raise RuntimeError('HOME firmware rollback unverified. See '+str(pending)+': '+', '.join(failed)) from error
        pending.unlink()
        raise
    pending.unlink()


def propose_home(arm, raw, selected=(True, True, True, True)):
    raw = tuple(raw)
    selected = tuple(selected)
    if len(raw) != 4 or len(selected) != 4 or not any(selected):
        raise ValueError('Select at least one joint to realign')
    if any(not isinstance(r, int) or not 0 <= r <= 4095 for r in raw):
        raise ValueError('Expected valid single-turn encoder readings')
    home = tuple(r if use else old for r, old, use in zip(raw, arm.home, selected))
    delta = tuple(new-old for new, old in zip(home, arm.home))
    # Keep the same continuous physical angle interval relative to HOME,
    # including intervals crossing the raw encoder boundary.
    low = tuple(lo+d for lo, d in zip(arm.low, delta))
    high = tuple(hi+d for hi, d in zip(arm.high, delta))
    candidate = replace(arm, home=home, low=low, high=high, hardware_verified=False)
    clipped = False
    return candidate, {'old_home_raw': list(arm.home), 'new_home_raw': list(home),
                       'delta_raw': list(delta), 'selected': list(selected),
                       'safe_min_raw': list(low), 'safe_max_raw': list(high),
                       'limits_clipped_at_encoder_boundary': clipped}


def save_home(arm, raw, selected=(True, True, True, True), path=None):
    from .model import Arm
    candidate, details = propose_home(arm, raw, selected)
    path = Path(path) if path else Path(__file__).resolve().parents[1]/'config'/'arm.json'
    if Arm.load(path) != arm:
        raise ValueError('Arm configuration changed externally; restart before realigning')
    text = path.read_text(encoding='utf-8')
    data = json.loads(text)
    data.update(joint_home_raw=list(candidate.home), joint_safe_min_raw=list(candidate.low),
                joint_safe_max_raw=list(candidate.high), hardware_verified=False)
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    directory = path.parent/'history'
    directory.mkdir(parents=True, exist_ok=True)
    backup = directory/f'arm-before-rehome-{stamp}.json'
    backup.write_text(text, encoding='utf-8')
    data['joint_limit_coordinates'] = 'continuous_raw_centered_on_home'
    data['last_rehome'] = {**details, 'recorded_at': datetime.now().astimezone().isoformat(),
                           'backup': str(backup), 'home_angles_deg': list(candidate.home_angles)}
    temp = path.with_name(f'.arm-rehome-{uuid.uuid4().hex}.tmp')
    try:
        temp.write_text(json.dumps(data, indent=2)+'\n', encoding='utf-8')
        temp.replace(path)
    finally:
        if temp.exists():
            temp.unlink()
    return candidate, {**details, 'backup': str(backup)}
