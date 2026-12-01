"""Re-express public joint angles around HOME without moving physical geometry."""
from dataclasses import replace
from datetime import datetime
import json
from pathlib import Path

from .camera_calibration import camera_geometry
from .model import Arm


def zero_home_model(arm):
    return replace(arm, home_angles=(0, 0, 0, 0),
                   geometry_offsets=tuple(a+b for a, b in zip(arm.geometry_offsets, arm.home_angles)))


def migrate_zero_home(config_path, fit_path):
    config_path, fit_path = Path(config_path), Path(fit_path)
    old = Arm.load(config_path); new = zero_home_model(old)
    if new == old:
        return new
    original = config_path.read_text(encoding='utf-8')
    fit_text = fit_path.read_text(encoding='utf-8')
    fit = json.loads(fit_text)
    if json.dumps(fit['geometry'], sort_keys=True) != json.dumps(camera_geometry(old), sort_keys=True):
        raise ValueError('Camera fit differs from the current arm; no reference migration saved')
    fit['geometry'] = camera_geometry(new)  # Physical head axes and fitted ray matrix are unchanged.
    data = json.loads(original)
    data['joint_home_angles_deg'] = list(new.home_angles)
    data['joint_geometry_offsets_deg'] = list(new.geometry_offsets)
    data.setdefault('assumptions', []).append('Public joint angles are HOME-relative zeros. FK adds fixed geometric offsets internally; raw HOME and limits are unchanged.')
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    history = config_path.parent/'history'; history.mkdir(parents=True, exist_ok=True)
    (history/f'arm-before-zero-reference-{stamp}.json').write_text(original, encoding='utf-8')
    (history/f'camera-fit-before-zero-reference-{stamp}.json').write_text(fit_text, encoding='utf-8')
    try:
        for path, value in ((config_path, data), (fit_path, fit)):
            tmp = path.with_suffix('.zero-reference.tmp')
            tmp.write_text(json.dumps(value, indent=2)+'\n', encoding='utf-8')
            tmp.replace(path)
    except Exception:
        config_path.write_text(original, encoding='utf-8')
        fit_path.write_text(fit_text, encoding='utf-8')
        raise
    return new
