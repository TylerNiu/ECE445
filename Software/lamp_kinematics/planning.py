"""Table dot + light direction -> validated joint path, with optional fixed Z."""
import math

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
    heights = _height_choices(arm, safety, seed, height) if distance_mm is None else [safety.table_z+distance_mm*math.sin(math.radians(elevation))]
    if distance_mm is not None and heights[0] <= safety.table_z+safety.floor_clearance:
        raise IKError('Requested distance/tilt puts the camera below the tabletop clearance')
    a, b = math.radians(elevation), math.radians(azimuth)
    direction = (math.cos(a)*math.cos(b), math.cos(a)*math.sin(b), -math.sin(a))
    # Target and beam must lie in one vertical plane through the base axis,
    # regardless of the freely chosen source height.
    if elevation != 90 and abs(-x*math.sin(b)+y*math.cos(b)) > 1e-6:
        raise IKError("This planar arm cannot realize that azimuth at this dot. Use the dot's radial azimuth (or its opposite), or a vertical beam.")

    def check_cancelled():
        if cancelled and cancelled():
            raise IKError("IK calculation cancelled")

    reasons = []
    pose_count = 0
    all_candidates = []
    for source_z in heights:
        check_cancelled()
        distance = (source_z-safety.table_z)/math.sin(a)
        source = (x-distance*direction[0], y-distance*direction[1], source_z)
        rho = math.hypot(*source[:2])
        if rho > 1e-7:
            bearing = math.degrees(math.atan2(source[1], source[0]))
            yaws = (bearing, wrapped(bearing+180))
        else:
            yaws = (seed[0],) if elevation == 90 else (azimuth, wrapped(azimuth+180))
        candidates = []
        for yaw in yaws:
            yaw_rad = math.radians(yaw)
            # Negative radius and inward/downward beam directions are valid.
            # Project the world direction into each oriented base-yaw plane.
            horizontal = direction[0]*math.cos(yaw_rad)+direction[1]*math.sin(yaw_rad)
            pitch = math.degrees(math.atan2(direction[2], horizontal))
            try:
                candidates.extend(arm.inverse(source, pitch, seed, yaw_deg=yaw))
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
                safety.validate_raw_transition(start_raw, start_raw, end_raw)
            safety.validate_raw_transition(end_raw, end_raw, end_raw)
            actual = table_observation(arm, end_raw, safety.table_z)
            hit = actual["table_hit_mm"]
            if hit is None:
                raise IKError("Rounded beam does not point down at the table")
            yaw_radians = math.radians(actual['yaw_deg'])
            camera_radius = actual['position_mm'][0]*math.cos(yaw_radians)+actual['position_mm'][1]*math.sin(yaw_radians)
            target_radius = x*math.cos(yaw_radians)+y*math.sin(yaw_radians)
            return {"start": tuple(start_raw), "end": tuple(end_raw),
                    "angles_deg": end_q, "table_target_mm": (x, y, safety.table_z),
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
                    "rounded_camera_target_distance_mm": math.dist(actual['position_mm'], (x, y, safety.table_z)),
                    "selection_policy": "minimum total joint travel; then maximum joint travel; then camera distance from base",
                    "total_motor_travel_deg": sum(abs(a-b)*360/arm.counts for a, b in zip(arm.continuous_raw(end_raw), arm.continuous_raw(start_raw))),
                    "maximum_motor_travel_deg": max(abs(a-b)*360/arm.counts for a, b in zip(arm.continuous_raw(end_raw), arm.continuous_raw(start_raw))),
                    "rounded_beam_hit_mm": hit,
                    "rounded_spot_error_mm": math.dist(hit, (x, y, safety.table_z)),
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
    xy = finite(xy, 2)
    elevation, azimuth = finite((elevation, azimuth), 2)
    if not 0 <= elevation <= 90:
        raise IKError("Requested tilt must be within 0-90 degrees")
    safety.check_raw(start_raw)  # Invalid current pose is not an angle problem.
    seed = arm.raw_to_angles(start_raw)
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

    check_cancelled()
    try:
        return annotated(plan_table(arm, safety, start_raw, xy, elevation, azimuth, height, cancelled, independent,
                                    distance_mm=distance_mm), False)
    except IKError as exc:
        reason = str(exc)
    bearing = math.degrees(math.atan2(xy[1], xy[0])) if math.hypot(*xy) > 1e-7 else azimuth
    azimuths = (bearing, wrapped(bearing+180), azimuth)

    def score(candidate):
        tilt, yaw = map(math.radians, candidate)
        a, b = math.radians(elevation), math.radians(azimuth)
        return -(math.sin(a)*math.sin(tilt)+math.cos(a)*math.cos(tilt)*math.cos(yaw-b))

    def find(candidates):
        for tilt, yaw in sorted(set(candidates), key=score):
            check_cancelled()
            try:
                return plan_table(arm, safety, start_raw, xy, tilt, yaw, height, cancelled, independent,
                                  distance_mm=distance_mm)
            except IKError:
                continue
        return None

    tilts = set(float(i) for i in range(1, 91))
    if elevation > 0:
        tilts.add(elevation)
    live = table_observation(arm, start_raw, safety.table_z)
    if live["elevation_deg"] > 0:
        tilts.add(live["elevation_deg"])
    plan = find((a, b) for a in tilts for b in azimuths)
    if plan is None:
        mode = (f'fixed camera-target distance={distance_mm:g} mm' if distance_mm is not None else
                "automatic height" if height is None else f"fixed source Z={height:g} mm")
        raise IKError(f"No safe angle substitute found in the bounded search ({mode}). "
                      "A pose may exist with a different height or a different path. Requested-angle failure: "+reason)
    best = (plan["elevation_deg"], plan["azimuth_deg"])
    refined = [(round(best[0]+i*.1, 6), b) for i in range(-10, 11) for b in azimuths
               if 0 < best[0]+i*.1 <= 90 and score((best[0]+i*.1, b)) < score(best)-1e-12]
    better = find(refined)
    return annotated(better or plan, True, reason)
