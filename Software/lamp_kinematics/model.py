"""Yaw plus three parallel pitch joints; public lengths in mm and angles in degrees."""
from dataclasses import dataclass
from functools import cached_property
from itertools import product
import json
import math
from pathlib import Path


class IKError(ValueError):
    """A target has no admissible solution in the supported model."""


def finite(values, count):
    values = tuple(float(v) for v in values)
    if len(values) != count or not all(math.isfinite(v) for v in values):
        raise ValueError(f"Expected {count} finite numbers")
    return values


def wrapped(angle):
    return (angle + 180) % 360 - 180


@dataclass(frozen=True)
class Arm:
    lengths: tuple
    height: float
    counts: float
    home: tuple
    low: tuple
    high: tuple
    signs: tuple
    hardware_verified: bool = False
    home_angles: tuple = (0, 0, 0, 0)
    geometry_offsets: tuple = (0, 0, 0, 0)

    def __post_init__(self):
        finite(self.lengths, 3)
        if min(self.lengths) <= 0 or not math.isfinite(self.height) or self.height < 0:
            raise ValueError("Link lengths must be positive and shoulder height nonnegative")
        if not math.isfinite(self.counts) or self.counts <= 0:
            raise ValueError("Invalid encoder scale")
        for values in (self.home, self.low, self.high, self.signs):
            finite(values, 4)
        finite(self.home_angles, 4)
        finite(self.geometry_offsets, 4)
        for h, lo, hi, sign in zip(self.home, self.low, self.high, self.signs):
            if sign not in (-1, 1) or not (0 <= h <= 4095 and lo <= h <= hi and hi-lo < self.counts):
                raise ValueError("Invalid raw calibration or direction")

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path else Path(__file__).resolve().parents[1] / "config" / "arm.json"
        data = json.loads(path.read_text(encoding="utf-8"))
        return cls(tuple(data["lengths_mm"]), float(data["shoulder_height_mm"]),
                   float(data["counts_per_revolution"]), tuple(data["joint_home_raw"]),
                   tuple(data["joint_safe_min_raw"]), tuple(data["joint_safe_max_raw"]),
                   tuple(data["joint_raw_sign"]), data.get("hardware_verified", False),
                   tuple(data.get("joint_home_angles_deg", (0, 0, 0, 0))),
                   tuple(data.get('joint_geometry_offsets_deg', (0, 0, 0, 0))))

    def geometric_angles(self, angles):
        """Public joint coordinates -> physical FK convention (shoulder from +X)."""
        return tuple(q+d for q, d in zip(finite(angles, 4), self.geometry_offsets))

    def public_angles(self, geometric):
        return tuple(q-d for q, d in zip(finite(geometric, 4), self.geometry_offsets))

    def continuous_raw(self, raw):
        raw = finite(raw, 4)
        if any(not 0 <= r <= 4095 for r in raw):
            raise ValueError('Invalid single-turn encoder reading')
        half = self.counts/2
        return tuple(h+(r-h+half) % self.counts-half for r, h in zip(raw, self.home))

    def continuous_to_angles(self, raw, enforce_limits=True):
        raw = finite(raw, 4)
        angles = tuple(z+s*(r-h)*360/self.counts for r, h, s, z in zip(raw, self.home, self.signs, self.home_angles))
        if enforce_limits:
            for i, (r, lo, hi) in enumerate(zip(raw, self.low, self.high)):
                if not lo <= r <= hi:
                    ends = sorted(self.home_angles[i]+self.signs[i]*(v-self.home[i])*360/self.counts for v in (lo, hi))
                    raise ValueError(f'ID{i+1}: {angles[i]:.2f}° outside ACTIVE saved limits [{ends[0]:.2f}°, {ends[1]:.2f}°]')
        return angles

    def raw_deltas(self, a, b):
        return tuple(x-y for x, y in zip(self.continuous_raw(a), self.continuous_raw(b)))

    def raw_in_limits(self, ident, raw):
        values = list(self.home); values[ident-1] = raw
        value = self.continuous_raw(values)[ident-1]
        return self.low[ident-1] <= value <= self.high[ident-1]

    def raw_to_angles(self, raw, enforce_limits=True):
        return self.continuous_to_angles(self.continuous_raw(raw), enforce_limits)

    def angles_to_raw(self, angles):
        angles = finite(angles, 4)
        values = tuple(h + sign * (q-offset) * self.counts / 360
                       for q, h, sign, offset in zip(angles, self.home, self.signs, self.home_angles))
        # Check continuous angles before rounding; do not silently clip a target.
        if any(r < lo - 1e-8 or r > hi + 1e-8
               for r, lo, hi in zip(values, self.low, self.high)):
            raise ValueError("Joint angles outside supplied safe raw limits")
        return tuple(max(lo, min(hi, round(r))) % round(self.counts)
                     for r, lo, hi in zip(values, self.low, self.high))

    def joint_points(self, angles):
        """Base origin, shoulder, elbow, head joint, camera/reference in mm."""
        yaw, shoulder, elbow, head = map(math.radians, self.geometric_angles(angles))
        points = [(0.0, 0.0, 0.0), (0.0, 0.0, self.height)]
        radius, z, pitch = 0.0, self.height, 0.0
        for length, relative in zip(self.lengths, (shoulder, elbow, head)):
            pitch += relative
            radius += length * math.cos(pitch)
            z += length * math.sin(pitch)
            points.append((radius * math.cos(yaw), radius * math.sin(yaw), z))
        return points

    def forward(self, angles):
        yaw, shoulder, elbow, head = map(math.radians, self.geometric_angles(angles))
        pitch = shoulder + elbow + head
        return {"position_mm": self.joint_points(angles)[-1],
                "pitch_deg": math.degrees(pitch), "yaw_deg": math.degrees(yaw),
                "direction": (math.cos(pitch) * math.cos(yaw),
                              math.cos(pitch) * math.sin(yaw), math.sin(pitch))}

    def inverse(self, position, pitch_deg, seed=None, *, yaw_deg=None):
        """Find elbow and signed-radius branches for a camera/reference pose.

        Pitch is measured in the base joint's oriented vertical plane, not joint
        4's relative angle. Optional yaw fixes that plane's direction. Without
        yaw, both positive and negative source radii are searched; seed selects
        the nearest joint configuration.
        Solutions are ordered by squared joint travel from seed; no motors move.
        """
        x, y, z = finite(position, 3)
        pitch_deg, = finite((pitch_deg,), 1)
        seed = finite(self.home_angles if seed is None else seed, 4)
        self.angles_to_raw(seed)
        rho = math.hypot(x, y)
        if yaw_deg is not None:
            yaw_deg, = finite((yaw_deg,), 1)
            yaw_rad = math.radians(yaw_deg)
            if abs(-x*math.sin(yaw_rad)+y*math.cos(yaw_rad)) > 1e-6:
                raise IKError("Source is outside the requested base-yaw plane")
            branches = [(yaw_deg, x*math.cos(yaw_rad)+y*math.sin(yaw_rad))]
        elif rho > 1e-9:
            bearing = math.degrees(math.atan2(y, x))
            branches = [(bearing, rho), (bearing+180, -rho)]
        else:
            branches = [(self.geometric_angles(seed)[0], 0.)]
        return self._inverse_branches((x, y, z), pitch_deg, seed, branches)

    @cached_property
    def _inverse_limits(self):
        first = self.continuous_to_angles(self.low)
        second = self.continuous_to_angles(self.high)
        return tuple((min(a, b), max(a, b)) for a, b in zip(first, second))

    def _inverse_branches(self, position, pitch_deg, seed, branches):
        """Solve for prepared yaw/radius branches from a validated seed."""
        z = position[2]
        phi = math.radians(pitch_deg)
        a, b, c = self.lengths
        yaw_offset, shoulder_offset, elbow_offset, head_offset = self.geometry_offsets
        limits = self._inverse_limits
        head_radius = c*math.cos(phi)
        z_rel = z-self.height-c*math.sin(phi)

        def equivalents(angle, index):
            low, high = limits[index]
            first = math.ceil((low-angle-1e-8)/360)
            last = math.floor((high-angle+1e-8)/360)
            return [angle+360*k for k in range(first, last+1)]

        solutions = []
        geometrically_reachable = False
        for yaw, signed_radius in branches:
            r = signed_radius-head_radius
            cosine = (r*r + z_rel*z_rel - a*a - b*b)/(2*a*b)
            if abs(cosine) > 1+1e-10:
                continue
            geometrically_reachable = True
            yaw_options = equivalents(yaw-yaw_offset, 0)
            if not yaw_options:
                continue
            elbow_magnitude = math.acos(max(-1., min(1., cosine)))
            for elbow in (elbow_magnitude, -elbow_magnitude):
                elbow_options = equivalents(math.degrees(elbow)-elbow_offset, 2)
                if not elbow_options:
                    continue
                shoulder = math.atan2(z_rel, r)-math.atan2(b*math.sin(elbow), a+b*math.cos(elbow))
                shoulder_options = equivalents(math.degrees(shoulder)-shoulder_offset, 1)
                head_options = equivalents(pitch_deg-math.degrees(shoulder+elbow)-head_offset, 3)
                for q in product(yaw_options, shoulder_options, elbow_options, head_options):
                    try:
                        raw = self.angles_to_raw(q)
                    except ValueError:
                        continue
                    if any(max(abs(u-v) for u, v in zip(q, s["angles_deg"])) < 1e-7
                           for s in solutions):
                        continue
                    exact = self.forward(q)
                    error = math.dist(exact["position_mm"], position)
                    if error > 1e-5 or abs(wrapped(exact["pitch_deg"]-pitch_deg)) > 1e-7:
                        continue
                    quantized = self.forward(self.raw_to_angles(raw))
                    solutions.append({"angles_deg": q, "raw_preview": raw,
                                      "position_error_mm": error,
                                      "rounded_raw_position_error_mm": math.dist(quantized["position_mm"], position),
                                      "travel_cost": sum((u-v)**2 for u, v in zip(q, seed))})
        if not solutions:
            if not geometrically_reachable:
                raise IKError("Target is beyond the two-link wrist workspace for this head pitch")
            raise IKError("Geometrically reachable, but no IK branch satisfies the supplied joint limits")
        return sorted(solutions, key=lambda s: s["travel_cost"])

    def table_inverse(self, xy, elevation_deg, source_height_mm, seed=None):
        """Aim radially/down at table z=0; source height selects beam standoff.

        Beam azimuth is coupled to target bearing. Independent azimuth is not
        supported by this ideal planar mounting. Source uses camera reference.
        """
        x, y = finite(xy, 2)
        seed = finite(self.home_angles if seed is None else seed, 4)
        elevation_deg, source_height_mm = finite((elevation_deg, source_height_mm), 2)
        if not 0 < elevation_deg <= 90 or source_height_mm <= 0:
            raise ValueError("Elevation must be in (0, 90] degrees and source height positive")
        rho = math.hypot(x, y)
        yaw = math.atan2(y, x) if rho > 1e-9 else math.radians(finite(seed, 4)[0])
        retreat = source_height_mm / math.tan(math.radians(elevation_deg))
        source_radius = rho - retreat
        source = (source_radius * math.cos(yaw), source_radius * math.sin(yaw), source_height_mm)
        solutions, reasons = [], []
        for base_yaw, pitch in ((math.degrees(yaw), -elevation_deg),
                                 (math.degrees(yaw)+180, elevation_deg-180)):
            try:
                solutions.extend(self.inverse(source, pitch, seed, yaw_deg=base_yaw))
            except IKError as exc:
                reasons.append(str(exc))
        if not solutions:
            raise IKError("; ".join(dict.fromkeys(reasons)))
        solutions.sort(key=lambda s: s["travel_cost"])
        return {"table_target_mm": (x, y, 0), "source_target_mm": source,
                "elevation_deg": elevation_deg, "beam_azimuth_deg": math.degrees(yaw),
                "solutions": solutions}
