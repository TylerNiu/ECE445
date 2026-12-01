"""Validated, backed-up software joint limits; no servo writes."""
from dataclasses import replace
from datetime import datetime
import json
import math
from pathlib import Path
import uuid

from .model import Arm, finite


def angle_limits(arm):
    a, b = arm.continuous_to_angles(arm.low), arm.continuous_to_angles(arm.high)
    return tuple(min(x, y) for x, y in zip(a, b)), tuple(max(x, y) for x, y in zip(a, b))


def raw_intervals(arm, index):
    lo, hi, period = arm.low[index], arm.high[index], round(arm.counts)
    if math.floor(lo/period) == math.floor(hi/period):
        return [(lo % period, hi % period)]
    return [(0, hi % period), (lo % period, period-1)]


def encoder_angle_limits(arm):
    # This reports the currently supported NON-WRAPPING command interval, not
    # the circular encoder's full set of observable angles.
    ends = [[z+s*(r-h)*360/arm.counts for r in (0, 4095)]
            for z, s, h in zip(arm.home_angles, arm.signs, arm.home)]
    return (tuple(max(min(v), z-180) for v, z in zip(ends, arm.home_angles)),
            tuple(min(max(v), z+180) for v, z in zip(ends, arm.home_angles)))


def propose_limits(arm, minimum, maximum):
    minimum, maximum = finite(minimum, 4), finite(maximum, 4)
    low, high = [], []
    for i, (a, b, zero, home, sign) in enumerate(zip(minimum, maximum, arm.home_angles, arm.home, arm.signs)):
        if not a < b or not a <= zero <= b:
            raise ValueError(f'ID{i+1}: minimum must be below maximum and include HOME ({zero:g} degrees)')
        values = [home+sign*(v-zero)*arm.counts/360 for v in (a, b)]
        lo, hi = math.ceil(min(values)-1e-8), math.floor(max(values)+1e-8)
        if not lo < hi or b-a >= 360 or a < zero-180 or b >= zero+180:
            raise ValueError(f'ID{i+1}: limits must be within HOME−180° to HOME+180° and narrower than one turn')
        low.append(lo); high.append(hi)
    return replace(arm, low=tuple(low), high=tuple(high), hardware_verified=False)


def save_limits(arm, minimum, maximum, path=None):
    candidate = propose_limits(arm, minimum, maximum)
    path = Path(path) if path else Path(__file__).resolve().parents[1]/'config/arm.json'
    if Arm.load(path) != arm:
        raise ValueError('Configuration changed; reopen the limits editor before saving')
    original = path.read_text(encoding='utf-8')
    data = json.loads(original)
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    backup = path.parent/'history'/f'arm-before-limits-{stamp}.json'
    backup.parent.mkdir(parents=True, exist_ok=True)
    backup.write_text(original, encoding='utf-8')
    data.update(joint_safe_min_raw=list(candidate.low), joint_safe_max_raw=list(candidate.high), hardware_verified=False)
    data['joint_limit_coordinates'] = 'continuous_raw_centered_on_home'
    data['last_limits_edit'] = {'recorded_at': datetime.now().astimezone().isoformat(),
                               'minimum_deg': list(minimum), 'maximum_deg': list(maximum), 'backup': str(backup)}
    temp = path.with_name(f'.arm-limits-{uuid.uuid4().hex}.tmp')
    try:
        temp.write_text(json.dumps(data, indent=2)+'\n', encoding='utf-8')
        temp.replace(path)
    finally:
        if temp.exists(): temp.unlink()
    return candidate, {'backup': str(backup), 'safe_min_raw': list(candidate.low), 'safe_max_raw': list(candidate.high)}
