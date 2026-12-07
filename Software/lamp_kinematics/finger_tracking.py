"""Read-only, frame/encoder-aligned index-tip projection."""
import math

from .camera_calibration import moving_camera_ray


def pose_at(samples, captured_at, max_gap=.25):
    """Interpolate encoder positions at image time; refuse stale feedback."""
    samples = sorted(samples)
    if not samples or not math.isfinite(captured_at):
        raise ValueError('Waiting for motor feedback')
    nearest = min(samples, key=lambda item: abs(item[0]-captured_at))
    if abs(nearest[0]-captured_at) > max_gap:
        raise ValueError('No motor feedback near camera capture time')
    for (ta, a), (tb, b) in zip(samples, samples[1:]):
        if ta <= captured_at <= tb and 0 < tb-ta <= max_gap:
            fraction = (captured_at-ta)/(tb-ta)
            return tuple((x+fraction*((y-x+2048) % 4096-2048)) % 4096 for x, y in zip(a, b))
    return nearest[1]


def project_fingertip(calibration, arm, samples, detection, image_size, rotation, captured_at, now, *,
                      surface=None, surface_mode=None):
    if not calibration or not (calibration.get('homography') or calibration.get('pixel_to_head_ray')):
        raise ValueError('Load the saved camera alignment first')
    state = detection.get('state', 'unavailable')
    if state != 'found':
        raise ValueError({'no_hand': 'No hand detected', 'multiple_hands': 'Show only one hand',
                          'disabled': 'Index detection is disabled on the Pi'}.get(state, 'Waiting for index detection'))
    if not math.isfinite(captured_at) or not 0 <= now-captured_at <= .8:
        raise ValueError('Camera detection is stale')
    if list(image_size) != calibration['image_size'] or rotation != calibration['camera'].get('X-Rotation-Deg'):
        raise ValueError('Camera size/rotation changed; recalibrate')
    pixel = detection.get('pixel', [])
    if len(pixel) != 2 or not all(math.isfinite(v) for v in pixel) or not all(
            -.5 <= v <= n-.5 for v, n in zip(pixel, image_size)):
        raise ValueError('Invalid index fingertip pixel')
    raw = pose_at(samples, captured_at)
    ray = moving_camera_ray(calibration, arm, raw, pixel, surface=surface, surface_mode=surface_mode)
    source = detection.get('source')
    gesture = detection.get('gesture') if source == 'landmark' else None
    if source == 'optical_flow':
        gesture = 'tracking_only'
    return {**ray, 'pixel': list(pixel), 'captured_at': captured_at,
            'gesture': gesture if gesture in ('thumb_up', 'thumb_down', 'victory', 'tracking_only') else None}
