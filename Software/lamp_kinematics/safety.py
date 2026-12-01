"""Headless arm/table and self-collision checks, shared by preview and motion."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

from .model import finite


class SafetyViolation(ValueError):
    pass


def sub(a, b):
    return a[0]-b[0], a[1]-b[1], a[2]-b[2]


def dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def point_segment_distance(p, a, b):
    v = sub(b, a)
    return _point_direction_distance(p, a, v, dot(v, v))


def _point_direction_distance(point, origin, direction, length_squared):
    t = (max(0., min(1., dot(sub(point, origin), direction)/length_squared))
         if length_squared > 1e-15 else 0.)
    x, y, z = origin
    dx, dy, dz = direction
    return math.dist(point, (x+t*dx, y+t*dy, z+t*dz))


def segment_distance(a, b, c, d):
    """Exact minimum distance for finite 3D segments, including parallel cases."""
    u, v, w = sub(b, a), sub(d, c), sub(a, c)
    aa, bb, cc = dot(u, u), dot(u, v), dot(v, v)
    distance = min(_point_direction_distance(a, c, v, cc), _point_direction_distance(b, c, v, cc),
                   _point_direction_distance(c, a, u, aa), _point_direction_distance(d, a, u, aa))
    dd, ee = dot(u, w), dot(v, w)
    denominator = aa*cc-bb*bb
    if denominator > 1e-12 * max(aa*cc, 1):
        s, t = (bb*ee-cc*dd)/denominator, (aa*ee-bb*dd)/denominator
        if 0 <= s <= 1 and 0 <= t <= 1:
            distance = min(distance, math.dist(tuple(x+s*y for x, y in zip(a, u)),
                                               tuple(x+t*y for x, y in zip(c, v))))
    return distance


@dataclass(frozen=True)
class SafetyModel:
    arm: object
    table_z: float = 0.
    floor_clearance: float = 10.
    link_clearance: float = 10.

    def __post_init__(self):
        finite((self.table_z, self.floor_clearance, self.link_clearance), 3)
        if self.floor_clearance <= 0 or self.link_clearance <= 0:
            raise ValueError("Clearances must be positive")

    @classmethod
    def load(cls, arm, path=None):
        path = Path(path) if path else Path(__file__).resolve().parents[1]/"config"/"workspace.json"
        data = json.loads(path.read_text(encoding="utf-8"))
        values = finite((data["table_z_mm"], data["moving_link_floor_clearance_mm"],
                         data["nonadjacent_link_clearance_mm"]), 3)
        if min(values[1:]) <= 0:
            raise ValueError("Clearances must be positive")
        return cls(arm, *values)

    def _geometry(self, angles):
        self.arm.angles_to_raw(angles)
        points = self.arm.joint_points(angles)
        for index, p in enumerate(points[1:], 1):
            if p[2] < self.table_z+self.floor_clearance-1e-8:
                raise SafetyViolation(f"Point {index}: arm/joint too close to tabletop")
        segments = list(zip(points, points[1:]))
        distances = []
        for i in range(len(segments)):
            for j in range(i+2, len(segments)):
                distance = segment_distance(*segments[i], *segments[j])
                if distance < self.link_clearance-1e-8:
                    raise SafetyViolation(f"Links {i} and {j}: self-collision / insufficient clearance")
                distances.append((i, j, distance))
        return points, distances

    def check_pose(self, angles):
        self._geometry(finite(angles, 4))

    def check_raw(self, raw):
        self.check_pose(self.arm.raw_to_angles(raw))

    def _bounds(self, half_angles):
        delta = tuple(abs(math.radians(v)) for v in half_angles)
        a, b, c = self.arm.lengths
        return (0., 0., (delta[0]+delta[1])*a,
                (delta[0]+delta[1])*(a+b)+delta[2]*b,
                (delta[0]+delta[1])*(a+b+c)+delta[2]*(b+c)+delta[3]*c)

    def _certified(self, middle, half_angles):
        points, distances = self._geometry(middle)
        radius = self._bounds(half_angles)
        if any(p[2]-r < self.table_z+self.floor_clearance
               for p, r in zip(points[1:], radius[1:])):
            return False
        for i, j, distance in distances:
            if distance-max(radius[i:i+2])-max(radius[j:j+2]) < self.link_clearance:
                return False
        return True

    def validate_path(self, start, end, max_depth=16, cancelled=None):
        """Certify continuous joint interpolation via conservative motion bounds.

        Bounds enclose each point's entire sub-interval motion, rather than only
        checking discrete samples. Convex half-space containment covers whole links.
        """
        start, end = finite(start, 4), finite(end, 4)
        self.check_pose(start)
        self.check_pose(end)
        stack = [(start, end, 0)]
        visited = 0
        while stack:
            if cancelled and cancelled():
                raise SafetyViolation("Path calculation cancelled")
            a, b, depth = stack.pop()
            visited += 1
            if visited > 10000:
                raise SafetyViolation("Cannot certify path within calculation budget")
            middle = tuple((x+y)/2 for x, y in zip(a, b))
            half = tuple((y-x)/2 for x, y in zip(a, b))
            if self._certified(middle, half):
                continue
            if depth >= max_depth:
                raise SafetyViolation("Path too close to a boundary to certify")
            stack.extend(((a, middle, depth+1), (middle, b, depth+1)))
        return visited

    def validate_box(self, low, high, depth=0):
        """Enclose independent motor progress, not just synchronized interpolation."""
        middle = tuple((a+b)/2 for a, b in zip(low, high))
        half = tuple((b-a)/2 for a, b in zip(low, high))
        if self._certified(middle, half):
            return
        if depth >= 7:
            raise SafetyViolation("Next motor step too close to a safety boundary")
        axis = max(range(4), key=lambda i: abs(half[i]))
        left_high, right_low = list(high), list(low)
        left_high[axis] = right_low[axis] = middle[axis]
        self.validate_box(low, tuple(left_high), depth+1)
        self.validate_box(tuple(right_low), high, depth+1)

    def validate_raw_transition(self, actual, previous, upcoming, allowance=3):
        actual, previous, upcoming = (self.arm.continuous_raw(v) for v in (actual, previous, upcoming))
        raw_low = [min(a, p, u)-allowance for a, p, u in zip(actual, previous, upcoming)]
        raw_high = [max(a, p, u)+allowance for a, p, u in zip(actual, previous, upcoming)]
        a, b = self.arm.continuous_to_angles(raw_low), self.arm.continuous_to_angles(raw_high)
        low = tuple(min(x, y) for x, y in zip(a, b))
        high = tuple(max(x, y) for x, y in zip(a, b))
        self.validate_box(low, high)

    def sample_workspace(self, count=450):
        """Display-only samples of valid camera positions; never used as a guard."""
        def halton(n, base):
            result, factor = 0., 1.
            while n:
                factor /= base
                result += factor*(n % base)
                n //= base
            return result
        points = []
        for n in range(1, count*3+1):
            raw = [lo+halton(n, base)*(hi-lo)
                   for lo, hi, base in zip(self.arm.low, self.arm.high, (2, 3, 5, 7))]
            try:
                q = self.arm.continuous_to_angles(raw)
                self.check_pose(q)
                points.append(self.arm.forward(q)["position_mm"])
            except ValueError:
                continue
            if len(points) >= count:
                break
        return points
