"""Explicit azimuth conventions; the two vectors point in opposite directions."""
from .model import finite, wrapped


def camera_side_to_beam(azimuth):
    angle, = finite((azimuth,), 1)
    return wrapped(angle+180)


def beam_to_camera_side(azimuth):
    angle, = finite((azimuth,), 1)
    return wrapped(angle+180)
