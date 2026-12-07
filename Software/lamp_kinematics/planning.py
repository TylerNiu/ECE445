"""Table or elevated target and light direction -> validated joint path."""
import math

import numpy as np

from .joint_limits import angle_limits
from .model import IKError, finite, wrapped


def table_observation(arm, raw, table_z=0., enforce_limits=True):
    """Measured model pose, world beam angles, and forward tabletop intersection."""
    q = arm.raw_to_angles(raw, enforce_limits=enforce_limits)
    pose = arm.forward(q)
    p, d = pose["position_mm"], pose["direction"]
    result = {**pose, "raw": tuple(raw), "angles_deg": q,
              "elevation_deg": math.degrees(math.atan2(-d[2], math.hypot(*d[:2]))),
              "azimuth_deg": math.degrees(math.atan2(d[1], d[0])) if math.hypot(*d[:2]) > 1e-9 else q[0],
              "table_hit_mm": None}
    if d[2] < -1e-9 and p[2] > table_z:
        distance = (table_z-p[2])/d[2]
        result["table_hit_mm"] = tuple(a+distance*b for a, b in zip(p, d))
    return result


def plan_look_forward(arm, safety, start_raw, cancelled):
    """Level the beam without rotating the base or reversing its heading."""
    live = table_observation(arm, start_raw, safety.table_z)
    if live['elevation_deg'] <= 5:
        raise IKError('Aim the lamp downward before using the V sign')
    # At vertical, use the base's forward heading.
    pitch = live['pitch_deg']
    horizontal_pitch = 180. if math.cos(math.radians(pitch)) < -1e-9 else 0.
    return _plan_view_pitch(arm, safety, live, horizontal_pitch, cancelled)


def plan_desk_view(arm, safety, start_raw, previous_goal, desk_pose, table_radius, cancelled):
    """Return to a certified pose that can see the tabletop disk."""
    live = table_observation(arm, start_raw, safety.table_z)
    if desk_pose is not None:
        try:
            return _view_path(arm, safety, live, desk_pose, previous_goal, table_radius, cancelled)
        except ValueError:
            pass

    # If the old desk pose is unreachable from here, try pitching down
    # without changing the current horizontal heading.
    backwards = math.cos(math.radians(live['pitch_deg'])) < -1e-9
    for tilt in (45., 60., 75.):
        try:
            return _plan_view_pitch(arm, safety, live, 180+tilt if backwards else -tilt, cancelled,
                                    previous_goal=previous_goal, table_radius=table_radius)
        except IKError:
            if cancelled():
                break
    raise IKError('No safe path to a pose that can see the desk')


def _view_path(arm, safety, live, end, previous_goal, table_radius, cancelled):
    end_view = table_observation(arm, end, safety.table_z)
    hit = end_view['table_hit_mm']
    if table_radius is not None and (hit is None or math.hypot(*hit[:2]) > table_radius):
        raise IKError('This pose does not see the tabletop disk')
    safety.validate_path(live['angles_deg'], end_view['angles_deg'], cancelled=cancelled)
    safety.validate_raw_transition(live['raw'], previous_goal, end)
    return {'start': live['raw'], 'end': tuple(end), 'beam_azimuth_deg': end_view['azimuth_deg']}


def _plan_view_pitch(arm, safety, live, pitch, cancelled, *, previous_goal=None, table_radius=None):
    seed = live['angles_deg']
    lift = wrapped(pitch-live['pitch_deg'])
    minimum, maximum = angle_limits(arm)

    # Prefer the wrist alone. If it cannot reach the pitch, compensate with
    # either the shoulder or elbow in 5-degree steps.
    candidates = [seed[:3]+(seed[3]+lift,)]
    for joint in (1, 2):
        low = minimum[joint]-seed[joint]
        high = maximum[joint]-seed[joint]
        offsets = {low, high}
        offsets.update(i*5. for i in range(math.ceil(low/5), math.floor(high/5)+1))
        for offset in offsets-{0.}:
            q = list(seed)
            q[joint] += offset
            q[3] += lift-offset
            candidates.append(tuple(q))
    for q in sorted(candidates, key=lambda values: sum(abs(a-b) for a, b in zip(values, seed))):
        if cancelled():
            raise IKError('Camera re-aiming cancelled')
        try:
            end = arm.angles_to_raw(q)
            return _view_path(arm, safety, live, end, previous_goal or live['raw'], table_radius, cancelled)
        except ValueError:
            continue
    raise IKError('No safe pitch change at the current azimuth')


def _height_choices(arm, safety, seed, height):
    if height is not None:
        height, = finite((height,), 1)
        if height <= safety.table_z+safety.floor_clearance:
            raise IKError("Source Z must be above the tabletop clearance")
        return [height]
    # Include the exact live height plus a 2 mm grid through the enclosing
    # reach. Final selection compares joint travel across all these heights.
    current = arm.forward(seed)["position_mm"][2]
    low, high = safety.table_z+safety.floor_clearance, arm.height+sum(arm.lengths)
    choices = {current, high}
    choices.update(float(z) for z in range(math.ceil(low), math.floor(high)+1, 2))
    return sorted((z for z in choices if low < z <= high+1e-8), key=lambda z: abs(z-current))


def _fixed_distance(safety, height, distance_mm):
    if distance_mm is None:
        return None
    if height is not None:
        raise IKError('Choose fixed camera-target distance or fixed source height, not both')
    distance_mm, = finite((distance_mm,), 1)
    if distance_mm <= safety.floor_clearance:
        raise IKError('Camera-target distance must exceed the tabletop clearance')
    return distance_mm


def plan_table(arm, safety, start_raw, xy, elevation, azimuth, height=None, cancelled=None, independent=False, distance_mm=None):
    x, y = finite(xy, 2)
    elevation, azimuth = finite((elevation, azimuth), 2)
    if not 0 < elevation <= 90:
        raise IKError("Use elevation (0, 90] from table")
    seed = arm.raw_to_angles(start_raw)
    safety.check_pose(seed)
    distance_mm = _fixed_distance(safety, height, distance_mm)
    return _plan_target(arm, safety, start_raw, seed, (x, y), elevation, azimuth,
                       height, cancelled, independent, distance_mm)


def _plan_target(arm, safety, start_raw, seed, xy, elevation, azimuth, height,
                 cancelled, independent, distance_mm, *, target_z=None, previous_raw=None):
    """Try one direction with an already validated start pose and distance."""
    x, y = xy
    spatial = target_z is not None
    z = target_z if spatial else safety.table_z
    target = (x, y, z)
    heights = _height_choices(arm, safety, seed, height) if distance_mm is None else [z+distance_mm*math.sin(math.radians(elevation))]
    if distance_mm is not None and heights[0] <= safety.table_z+safety.floor_clearance:
        raise IKError('Requested distance/tilt puts the camera below the tabletop clearance')
    a, b = math.radians(elevation), math.radians(azimuth)
    direction = (math.cos(a)*math.cos(b), math.cos(a)*math.sin(b), -math.sin(a))
    # Target and beam must lie in one vertical plane through the base axis,
    # regardless of the freely chosen source height.
    vertical = abs(elevation) == 90
    if not vertical and abs(-x*math.sin(b)+y*math.cos(b)) > 1e-6:
        raise IKError("This planar arm cannot realize that azimuth at this dot. Use the dot's radial azimuth (or its opposite), or a vertical beam.")

    def check_cancelled():
        if cancelled and cancelled():
            raise IKError("IK calculation cancelled")

    reasons = []
    pose_count = 0
    all_candidates = []
    prepared_inverse = getattr(arm, '_inverse_branches', None)
    for source_z in heights:
        check_cancelled()
        distance = distance_mm if distance_mm is not None else (source_z-z)/math.sin(a)
        source = (x-distance*direction[0], y-distance*direction[1], source_z)
        rho = math.hypot(*source[:2])
        if rho > 1e-7:
            bearing = math.degrees(math.atan2(source[1], source[0]))
            yaws = (bearing, wrapped(bearing+180))
        else:
            yaws = (seed[0],) if vertical else (azimuth, wrapped(azimuth+180))
        candidates = []
        for yaw in yaws:
            yaw_rad = math.radians(yaw)
            cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
            # Negative radius and inward/downward beam directions are valid.
            # Project the world direction into each oriented base-yaw plane.
            horizontal = direction[0]*cy+direction[1]*sy
            pitch = math.degrees(math.atan2(direction[2], horizontal))
            try:
                if prepared_inverse is None:
                    candidates.extend(arm.inverse(source, pitch, seed, yaw_deg=yaw))
                else:
                    # These yaws come from the source bearing or a source at the base axis.
                    radius = source[0]*cy+source[1]*sy
                    candidates.extend(prepared_inverse(source, pitch, seed, ((yaw, radius),)))
            except IKError as exc:
                if str(exc) not in reasons:
                    reasons.append(str(exc))
        pose_count += len(candidates)
        for solution in candidates:
            raw = solution['raw_preview']
            moves = [abs(a-b)*360/arm.counts for a, b in zip(arm.continuous_raw(raw), arm.continuous_raw(start_raw))]
            all_candidates.append((sum(moves), max(moves), math.dist(source, (0, 0, 0)),
                                   source_z, source, solution))
    # Rank across ALL sampled source heights and both elbow/yaw branches before
    # expensive path checks. The first reachable height is not necessarily near
    # the current joint posture.
    for _, _, _, source_z, source, solution in sorted(all_candidates, key=lambda item: item[:3]):
        check_cancelled()
        try:
            end_raw = solution["raw_preview"]
            end_q = arm.raw_to_angles(end_raw)
            proof = safety.validate_path(seed, end_q, cancelled=cancelled)
            if independent:
                safety.validate_raw_transition(start_raw, start_raw if previous_raw is None else previous_raw, end_raw)
            safety.validate_raw_transition(end_raw, end_raw, end_raw)
            actual = table_observation(arm, end_raw, safety.table_z)
            hit = actual["table_hit_mm"]
            if spatial:
                origin, beam = actual['position_mm'], actual['direction']
                depth = sum((p-o)*d for p, o, d in zip(target, origin, beam))
                if depth <= 0:
                    raise IKError("Rounded beam points away from the target")
                hit = tuple(o+depth*d for o, d in zip(origin, beam))
            if hit is None:
                raise IKError("Rounded beam does not point down at the table")
            yaw_radians = math.radians(actual['yaw_deg'])
            camera_radius = actual['position_mm'][0]*math.cos(yaw_radians)+actual['position_mm'][1]*math.sin(yaw_radians)
            target_radius = x*math.cos(yaw_radians)+y*math.sin(yaw_radians)
            target_key = 'target_mm' if spatial else 'table_target_mm'
            return {"start": tuple(start_raw), "end": tuple(end_raw),
                    "angles_deg": end_q, target_key: target,
                    "base_yaw_deg": end_q[0], "beam_azimuth_deg": actual['azimuth_deg'],
                    "camera_position_mm": actual['position_mm'],
                    "camera_behind_base_heading": camera_radius < -1e-6,
                    "target_behind_base_heading": target_radius < -1e-6,
                    "target_bearing_deg": math.degrees(math.atan2(y, x)),
                    "source_target_mm": source, "elevation_deg": elevation,
                    "azimuth_deg": azimuth, "height_mm": source_z,
                    "height_automatic": height is None and distance_mm is None,
                    "height_search_step_mm": 2 if height is None and distance_mm is None else None,
                    "distance_fixed": distance_mm is not None,
                    "camera_target_distance_mm": distance,
                    "requested_camera_target_distance_mm": distance_mm,
                    "rounded_camera_target_distance_mm": math.dist(actual['position_mm'], target),
                    "selection_policy": "minimum total joint travel; then maximum joint travel; then camera distance from base",
                    "total_motor_travel_deg": sum(abs(a-b)*360/arm.counts for a, b in zip(arm.continuous_raw(end_raw), arm.continuous_raw(start_raw))),
                    "maximum_motor_travel_deg": max(abs(a-b)*360/arm.counts for a, b in zip(arm.continuous_raw(end_raw), arm.continuous_raw(start_raw))),
                    "rounded_beam_hit_mm": hit,
                    "rounded_spot_error_mm": math.dist(hit, target),
                    "certified_path_intervals": proof}
        except ValueError as exc:
            check_cancelled()
            if str(exc) not in reasons:
                reasons.append(str(exc))
    mode = (f'fixed camera-target distance={distance_mm:g} mm' if distance_mm is not None else
            "automatic source-height search" if height is None else f"fixed source Z={height:g} mm")
    problem = "Joint solutions exist, but no safe direct path/stop margin was certified" if pose_count else "No joint-limit-compatible pose found"
    raise IKError(f"{problem} with {mode}: " + "; ".join(reasons))


def plan_table_auto(arm, safety, start_raw, xy, elevation, azimuth, height=None, cancelled=None, independent=False, distance_mm=None):
    """Keep target (and explicit height); substitute a safe light direction.

    Search supported azimuth planes at one-degree tilt spacing, then refine
    around the best feasible grid result to 0.1 degree. This is not a global
    continuous optimum. Exact requested angles are always tried first.
    """
    return _plan_auto(arm, safety, start_raw, xy, elevation, azimuth, height,
                      cancelled, independent, distance_mm)


def plan_spatial(arm, safety, start_raw, point, elevation, azimuth, *, distance_mm,
                 auto_angles, cancelled=None, independent=False):
    """Aim at an elevated point with a fixed camera-to-target distance."""
    x, y, z = finite(point, 3)
    if z <= safety.table_z or distance_mm is None:
        raise IKError('An elevated target needs a fixed camera-target distance')
    if auto_angles:
        return _plan_auto(arm, safety, start_raw, (x, y), elevation, azimuth, None,
                          cancelled, independent, distance_mm, target_z=z)
    elevation, azimuth = finite((elevation, azimuth), 2)
    if not -90 <= elevation <= 90:
        raise IKError('Use tilt within -90 to 90 degrees')
    seed = arm.raw_to_angles(start_raw)
    safety.check_pose(seed)
    distance_mm = _fixed_distance(safety, None, distance_mm)
    return _plan_target(arm, safety, start_raw, seed, (x, y), elevation, azimuth,
                       None, cancelled, independent, distance_mm, target_z=z)


def _sphere_pitch_samples(arm, seed, limits, radius, height, reach, live_pitch):
    """Sample the full circle plus angles that leave a joint at its measured angle."""
    a, b, _ = arm.lengths
    _, shoulder, elbow, wrist = map(math.radians, arm.geometric_angles(seed))
    samples = [live_pitch]

    def add_circle_hits(r, z, orbit, separation, shift=0.):
        center = math.hypot(r, z)
        if center < 1e-9 or orbit < 1e-9:
            return
        cosine = (center*center+orbit*orbit-separation*separation)/(2*center*orbit)
        if abs(cosine) <= 1:
            center_angle = math.atan2(z, r)-shift
            delta = math.acos(cosine)
            samples.extend(wrapped(math.degrees(p)) for p in (center_angle-delta, center_angle+delta))

    elbow_angles = (elbow, 0., *(math.radians(limit[2]+arm.geometry_offsets[2]) for limit in limits))
    for angle in elbow_angles:
        wrist_radius = math.sqrt(a*a+b*b+2*a*b*math.cos(angle))
        add_circle_hits(radius, height, reach, wrist_radius)
    combined_r, combined_z = reach+b*math.cos(wrist), -b*math.sin(wrist)
    combined_radius, shift = math.hypot(combined_r, combined_z), math.atan2(combined_z, combined_r)
    for yaw_sign in (1., -1.):
        add_circle_hits(radius-yaw_sign*a*math.cos(shoulder), height-a*math.sin(shoulder), reach, b)
        add_circle_hits(radius, height, combined_radius, a, yaw_sign*shift)
    return np.append(np.arange(-180., 180., .5), samples)


def plan_sphere_min_travel(arm, safety, start_raw, point, azimuth, *, distance_mm,
                           auto_angles, cancelled=None, previous_raw=None):
    """Find the least joint travel over sampled beam pitches at a fixed distance."""
    x, y, z = finite(point, 3)
    azimuth, = finite((azimuth,), 1)
    if z <= safety.table_z or distance_mm is None:
        raise IKError('Sphere aiming needs an elevated target and a camera-target distance')
    distance = _fixed_distance(safety, None, distance_mm)
    seed = arm.raw_to_angles(start_raw)
    safety.check_pose(seed)
    live = arm.forward(seed)
    radius = math.hypot(x, y)
    bearing = math.degrees(math.atan2(y, x)) if radius > 1e-7 else live['yaw_deg'] if auto_angles else azimuth
    bearing_rad = math.radians(bearing)
    beam = live['direction']
    live_pitch = math.degrees(math.atan2(beam[2], beam[0]*math.cos(bearing_rad)+beam[1]*math.sin(bearing_rad)))
    limits = angle_limits(arm)
    shoulder_length, elbow_length, head_length = arm.lengths
    reach = distance+head_length
    pitches = _sphere_pitch_samples(arm, seed, limits, radius, z-arm.height, reach, live_pitch)
    direction_azimuths = np.where(np.abs(pitches) <= 90., bearing, wrapped(bearing+180.))
    tilts = np.where(np.abs(pitches) <= 90., -pitches, pitches-np.copysign(180., pitches))

    # Rank encoder travel for both base and elbow branches together. Full FK,
    # collision and path checks are reserved for the best-ranked directions.
    pitch = np.deg2rad(pitches)[None, None, :]
    yaw_sign = np.array([1., -1.])[:, None, None]
    elbow_sign = np.array([1., -1.])[None, :, None]
    wrist_r = yaw_sign*(radius-reach*np.cos(pitch))
    wrist_z = z-arm.height-reach*np.sin(pitch)
    cosine = (wrist_r*wrist_r+wrist_z*wrist_z-shoulder_length**2-elbow_length**2)/(2*shoulder_length*elbow_length)
    elbow = elbow_sign*np.arccos(np.clip(cosine, -1., 1.))
    shoulder = np.arctan2(wrist_z, wrist_r)-np.arctan2(
        elbow_length*np.sin(elbow), shoulder_length+elbow_length*np.cos(elbow))
    head = np.where(yaw_sign > 0, pitch, np.pi-pitch)-shoulder-elbow
    yaw = np.deg2rad([bearing, wrapped(bearing+180.)])[:, None, None]
    angles = np.rad2deg(np.stack(np.broadcast_arrays(yaw, shoulder, elbow, head), axis=-1))
    angles -= arm.geometry_offsets
    low, high = map(np.asarray, limits)
    middle = (low+high)/2
    angles = middle+(angles-middle+180.) % 360.-180.
    raw = np.asarray(arm.home)+np.asarray(arm.signs)*(angles-arm.home_angles)*arm.counts/360
    within_limits = np.all((raw >= np.asarray(arm.low)-1e-8) & (raw <= np.asarray(arm.high)+1e-8), axis=-1)
    valid = within_limits & (np.abs(cosine) <= 1+1e-10) & (z-distance*np.sin(pitch) > safety.table_z+safety.floor_clearance)
    if not auto_angles:
        aligned = np.abs((direction_azimuths-azimuth+180.) % 360.-180.) <= 1e-6
        valid &= aligned | (np.abs(tilts) == 90.)
    moves = np.abs(np.rint(raw)-arm.continuous_raw(start_raw))
    totals = np.where(valid, moves.sum(axis=-1), np.inf)
    least = totals.min(axis=(0, 1))
    peak = np.where(valid & (totals == least), moves.max(axis=-1), np.inf).min(axis=(0, 1))
    best, best_score = None, (math.inf, math.inf)
    for index in np.lexsort((peak, least)):
        if cancelled and cancelled():
            raise IKError('Sphere aim calculation cancelled')
        if (least[index], peak[index]) >= best_score:
            break
        try:
            plan = _plan_target(arm, safety, start_raw, seed, (x, y), float(tilts[index]),
                                float(direction_azimuths[index]), None, cancelled, True, distance,
                                target_z=z, previous_raw=previous_raw)
        except IKError:
            continue
        travel = tuple(map(abs, arm.raw_deltas(plan['end'], start_raw)))
        score = (sum(travel), max(travel))
        if score < best_score:
            best, best_score = plan, score
    if best is None:
        raise IKError(f'No safe Sphere aim at {distance:g} mm')
    best['selection_policy'] = 'minimum total joint travel across sampled sphere aims'
    best['search_resolution_deg'] = .5
    return best


def _plan_auto(arm, safety, start_raw, xy, elevation, azimuth, height, cancelled,
               independent, distance_mm, *, target_z=None):
    xy = finite(xy, 2)
    elevation, azimuth = finite((elevation, azimuth), 2)
    minimum_tilt = -90 if target_z is not None else 0
    if not minimum_tilt <= elevation <= 90:
        raise IKError(f"Requested tilt must be within {minimum_tilt} to 90 degrees")
    seed = arm.raw_to_angles(start_raw)
    # Every candidate uses this same measured start. Validate it once here;
    # each new goal and its path still go through the safety checks below.
    safety.check_pose(seed)
    distance_mm = _fixed_distance(safety, height, distance_mm)
    if distance_mm is None:
        _height_choices(arm, safety, seed, height)  # Validate explicit height before fallback.

    def check_cancelled():
        if cancelled and cancelled():
            raise IKError("Angle search cancelled")

    def annotated(plan, adjusted, reason=None):
        a, b, c, d = map(math.radians, (elevation, azimuth, plan["elevation_deg"], plan["azimuth_deg"]))
        cosine = math.sin(a)*math.sin(c)+math.cos(a)*math.cos(c)*math.cos(b-d)
        plan.update({"angles_adjusted": adjusted,
                     "requested_elevation_deg": elevation, "requested_azimuth_deg": azimuth,
                     "direction_change_deg": math.degrees(math.acos(max(-1., min(1., cosine))))})
        if adjusted:
            plan["substitution_reason"] = reason
            plan["search_resolution_deg"] = .1
            plan["search_note"] = "Nearby feasible direction from bounded grid/refinement; not a global optimum"
        return plan

    def solve(tilt, yaw):
        return _plan_target(arm, safety, start_raw, seed, xy, tilt, yaw, height,
                           cancelled, independent, distance_mm, target_z=target_z)

    check_cancelled()
    try:
        if elevation == 0 and target_z is None:
            raise IKError("Use elevation (0, 90] from table")
        return annotated(solve(elevation, azimuth), False)
    except IKError as exc:
        reason = str(exc)
    bearing = math.degrees(math.atan2(xy[1], xy[0])) if math.hypot(*xy) > 1e-7 else azimuth
    azimuths = (bearing, wrapped(bearing+180), azimuth)
    off_plane = {yaw for yaw in azimuths
                 if abs(-xy[0]*math.sin(math.radians(yaw))+xy[1]*math.cos(math.radians(yaw))) > 1e-6}
    a, b = math.radians(elevation), math.radians(azimuth)
    sin_a, cos_a = math.sin(a), math.cos(a)

    def score(candidate):
        tilt, yaw = map(math.radians, candidate)
        return -(sin_a*math.sin(tilt)+cos_a*math.cos(tilt)*math.cos(yaw-b))

    def find(candidates):
        for tilt, yaw in sorted(set(candidates), key=score):
            if abs(tilt) != 90 and yaw in off_plane:
                continue
            check_cancelled()
            try:
                return solve(tilt, yaw)
            except IKError:
                continue
        return None

    low = -90 if target_z is not None else 1
    tilts = set(float(i) for i in range(low, 91))
    if target_z is not None or elevation > 0:
        tilts.add(elevation)
    live = table_observation(arm, start_raw, safety.table_z)
    if target_z is not None or live["elevation_deg"] > 0:
        tilts.add(live["elevation_deg"])
    plan = find((a, b) for a in tilts for b in azimuths)
    if plan is None:
        mode = (f'fixed camera-target distance={distance_mm:g} mm' if distance_mm is not None else
                "automatic height" if height is None else f"fixed source Z={height:g} mm")
        raise IKError(f"No safe angle substitute found in the bounded search ({mode}). "
                      "A pose may exist with a different height or a different path. Requested-angle failure: "+reason)
    best = (plan["elevation_deg"], plan["azimuth_deg"])
    refined = [(round(best[0]+i*.1, 6), b) for i in range(-10, 11) for b in azimuths
               if (minimum_tilt <= best[0]+i*.1 <= 90)
               and (target_z is not None or best[0]+i*.1 > 0)
               and score((best[0]+i*.1, b)) < score(best)-1e-12]
    better = find(refined)
    return annotated(better or plan, True, reason)
