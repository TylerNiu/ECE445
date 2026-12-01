"""Separate continuous joint geometry from unverified firmware boundary travel."""
import math
import json
from pathlib import Path
from .servo_bus import ServoFault


def probe_block_reason(path=None):
    path = Path(path) if path else Path(__file__).resolve().parents[1]/'config/wrap-probe-lock.json'
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
        if not data.get('further_probe_enabled', False):
            return 'ID2 long-way rotation was observed. Further crossing tests are disabled; recenter the encoder before continuing.'
    except (OSError, ValueError):
        return 'Crossing-test status is unreadable; test disabled.'
    return None


def require_verified_route(arm, start, end, check_target_margin=True):
    a, b = arm.continuous_raw(start), arm.continuous_raw(end)
    for ident, (x, y) in enumerate(zip(a, b), 1):
        encoded = end[ident-1]
        if check_target_margin and min(encoded, arm.counts-encoded) < 32:
            raise ServoFault(f'ID{ident}: powered goal is within 32 counts (2.8°) of the unsafe raw encoder boundary; '
                             'choose a target farther from the wrap point.', ident)
        if math.floor(x/arm.counts) != math.floor(y/arm.counts):
            raise ServoFault(f'ID{ident}: joint constraints and IK accept this wrapped range, but this move '
                             'crosses the servo firmware boundary. Short-path hardware execution is not verified; '
                             'recenter the encoder or validate multi-turn control before this move.', ident)
