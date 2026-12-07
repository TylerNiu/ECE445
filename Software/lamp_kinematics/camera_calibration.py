"""Four-mark fixed-pose planar calibration. No camera or motor commands."""
from dataclasses import asdict
import math

import numpy as np

from .planning import table_observation


def validate_quad(values):
    p = np.asarray(values, dtype=float)
    if p.shape != (4, 2) or not np.isfinite(p).all():
        raise ValueError('Expected four finite X/Y pairs')
    turns = []
    for i in range(4):
        a, b = p[(i+1)%4]-p[i], p[(i+2)%4]-p[(i+1)%4]
        turns.append(a[0]*b[1]-a[1]*b[0])
    scale = max(float(np.ptp(p[:, 0])*np.ptp(p[:, 1])), 1.)
    if not (all(t > scale*1e-7 for t in turns) or all(t < -scale*1e-7 for t in turns)):
        raise ValueError('Marks must form a non-crossing quadrilateral in clockwise/counterclockwise order')
    return p


def fit_mapping(pixels, table_xy):
    pixels, table_xy = validate_quad(pixels), validate_quad(table_xy)

    def normalize(points):
        center = points.mean(axis=0)
        scale = math.sqrt(2)/np.sqrt(((points-center)**2).sum(axis=1).mean())
        t = np.array([[scale, 0, -scale*center[0]], [0, scale, -scale*center[1]], [0, 0, 1.]])
        return (points-center)*scale, t

    src, source_t = normalize(pixels)
    dst, dest_t = normalize(table_xy)
    rows = []
    for (u, v), (x, y) in zip(src, dst):
        rows.extend(([-u, -v, -1, 0, 0, 0, x*u, x*v, x],
                     [0, 0, 0, -u, -v, -1, y*u, y*v, y]))
    _, singular, vt = np.linalg.svd(np.asarray(rows), full_matrices=True)
    if singular[-1] < singular[0]*1e-9:
        raise ValueError('Marks are too close to a degenerate arrangement')
    h = np.linalg.inv(dest_t) @ vt[-1].reshape(3, 3) @ source_t
    h /= np.linalg.norm(h)
    return h.tolist()


def map_pixel(matrix, pixel):
    h = np.asarray(matrix, dtype=float)
    p = np.asarray(pixel, dtype=float)
    if h.shape != (3, 3) or p.shape != (2,) or not np.isfinite(h).all() or not np.isfinite(p).all():
        raise ValueError('Invalid pixel mapping')
    q = h @ np.array([*p, 1.])
    if abs(q[2]) < 1e-10:
        raise ValueError('Pixel ray is parallel/too close to the table horizon')
    return (q[:2]/q[2]).tolist()


def reference_ray(matrix, pixel, camera_origin, table_z=0.):
    point = [*map_pixel(matrix, pixel), float(table_z)]
    vector = np.asarray(point)-np.asarray(camera_origin, dtype=float)
    length = np.linalg.norm(vector)
    if not math.isfinite(length) or length < 1e-9:
        raise ValueError('Invalid camera origin')
    return {'point_mm': point, 'origin_mm': list(camera_origin), 'direction': (vector/length).tolist()}


def head_rotation(angles):
    """Rigid head frame in world coordinates: Rz(yaw) Ry(-total pitch)."""
    yaw = math.radians(angles[0])
    pitch = math.radians(sum(angles[1:]))
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    return np.array([[cy*cp, -sy, -cy*sp], [sy*cp, cy, -sy*sp], [sp, 0., cp]])


def camera_geometry(arm):
    return {k: v for k, v in arm_signature(arm).items() if k not in ('home', 'low', 'high')}


def fitted_camera_parameters(calibration, arm):
    """Convert the survey fit into pixel rays in the rigid head frame.

    The exported model contains no table marks, homography, reference pose, or
    reference encoders. It is independent of subsequent encoder HOME offsets.
    """
    import json
    if json.dumps(calibration['arm'], sort_keys=True) != json.dumps(arm_signature(arm), sort_keys=True):
        raise ValueError('Camera survey does not match the arm reference used to fit it')
    h = np.asarray(calibration['homography'], dtype=float)
    origin = np.asarray(calibration['reference_pose']['position_mm'], dtype=float)
    z = float(calibration['table_z'])
    plane = np.array([[1., 0., -origin[0]], [0., 1., -origin[1]], [0., 0., z-origin[2]]])
    depths = [(h @ np.array([*p, 1.]))[2] for p in calibration['pixels']]
    sign = np.sign(np.median(depths))
    if not sign:
        raise ValueError('Degenerate reference ray sign')
    q = arm.raw_to_angles(calibration['reference_raw'], enforce_limits=False)
    matrix = head_rotation(arm.geometric_angles(q)).T @ (sign*plane @ h)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all() or abs(np.linalg.det(matrix)) < 1e-12:
        raise ValueError('Invalid fitted camera rays')
    return {'version': 2, 'kind': 'head_ray_fit', 'geometry': camera_geometry(arm),
            'pixel_to_head_ray': (matrix/np.linalg.norm(matrix)).tolist(),
            'image_size': calibration.get('image_size', [640, 480]),
            'camera': calibration.get('camera', {}), 'table_z': z,
            'note': 'Fitted pixel rays in rigid head coordinates; no retained table-point mapping.'}


def moving_camera_ray(calibration, arm, raw, pixel, *, surface=None, surface_mode=None):
    """Project a pixel from the measured head pose onto a tracking surface."""
    import json
    fit = calibration if calibration.get('kind') == 'head_ray_fit' else fitted_camera_parameters(calibration, arm)
    if json.dumps(fit['geometry'], sort_keys=True) != json.dumps(camera_geometry(arm), sort_keys=True):
        raise ValueError('Camera fit geometry/directions changed; recalibrate')
    matrix, uv = np.asarray(fit['pixel_to_head_ray'], dtype=float), np.asarray(pixel, dtype=float)
    if matrix.shape != (3, 3) or uv.shape != (2,) or not np.isfinite(matrix).all() or not np.isfinite(uv).all():
        raise ValueError('Invalid pixel calibration')
    q = arm.raw_to_angles(raw, enforce_limits=False)
    direction = head_rotation(arm.geometric_angles(q)) @ matrix @ np.array([*uv, 1.])
    norm = np.linalg.norm(direction)
    if not np.isfinite(direction).all() or norm < 1e-12:
        raise ValueError('Invalid camera ray')
    direction /= norm
    origin = np.asarray(arm.forward(q)['position_mm'])
    table_z = float(fit['table_z'])
    if surface is None:
        if direction[2] >= -1e-6 or origin[2] <= table_z:
            raise ValueError('This pixel ray does not point forward/down onto the table')
        point = origin+(table_z-origin[2])/direction[2]*direction
        kind = 'table'
    else:
        if not math.isclose(table_z, surface.table_z, abs_tol=1e-6):
            raise ValueError('Camera calibration and tracking surface have different tabletop heights')
        try:
            point, kind = surface.intersect(origin, direction, mode=surface_mode)
        except ValueError:
            if surface_mode is None:
                raise
            point, kind = None, surface_mode
    return {'point_mm': list(point) if point is not None else None, 'surface': kind, 'origin_mm': origin.tolist(),
            'direction': direction.tolist(), 'camera_raw': list(raw)}


def arm_signature(arm):
    # Calibration is invalidated when geometry, zeros, or encoder signs change.
    result = {key: value for key, value in asdict(arm).items() if key != 'hardware_verified'}
    if not any(arm.geometry_offsets):
        result.pop('geometry_offsets')  # Keep legacy zero-offset calibration files readable.
    return result



def survey_point(arm, raw, table_z=0.):
    observation = table_observation(arm, raw, table_z, enforce_limits=False)
    if observation['table_hit_mm'] is None or observation['direction'][2] >= -.001:
        raise ValueError('Aim the camera downward at the table before recording this mark')
    return observation


def image_to_canvas(pixel, image_size, canvas_size):
    w, h = image_size
    cw, ch = canvas_size
    scale = min(cw/w, ch/h)
    dw, dh = max(1, round(w*scale)), max(1, round(h*scale))
    return ((cw-dw)/2+(pixel[0]+.5)*dw/w,
            (ch-dh)/2+(pixel[1]+.5)*dh/h)


def canvas_to_image(position, image_size, canvas_size):
    w, h = image_size
    cw, ch = canvas_size
    scale = min(cw/w, ch/h)
    dw, dh = max(1, round(w*scale)), max(1, round(h*scale))
    x, y = ((position[0]-(cw-dw)/2)*w/dw-.5,
            (position[1]-(ch-dh)/2)*h/dh-.5)
    if not (-.5 <= x <= w-.5 and -.5 <= y <= h-.5):
        raise ValueError('Click inside the camera image')
    return (max(0., min(w-1., x)), max(0., min(h-1., y)))
