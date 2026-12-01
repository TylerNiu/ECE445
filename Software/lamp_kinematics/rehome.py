"""Software HOME realignment; preserves angular limits and backs up config."""
from dataclasses import replace
from datetime import datetime
import json
from pathlib import Path
import uuid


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
