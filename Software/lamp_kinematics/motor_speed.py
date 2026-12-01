"""Shared software speed policy; degrees/s are joint encoder degrees/s."""
import math

DEFAULT_SPEED_DEG_S = 14.
MAX_SPEED_DEG_S = 60.
DEFAULT_ACCELERATION = 1
MAX_ACCELERATION = 10
MAX_SPEED_RAW = round(MAX_SPEED_DEG_S*4096/360)


def validate_acceleration(value):
    if type(value) is not int or not 1 <= value <= MAX_ACCELERATION:
        raise ValueError(f"Use a whole-number acceleration from 1 to {MAX_ACCELERATION}")
    return value


def speed_to_raw(degrees_s, counts=4096):
    if not math.isfinite(degrees_s) or not .1 <= degrees_s <= MAX_SPEED_DEG_S:
        raise ValueError(f'Use speed 0.1–{MAX_SPEED_DEG_S:g} degrees/s')
    return max(1, round(degrees_s*counts/360))
