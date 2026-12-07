"""Monocular aiming surface in millimeters, centered at the base on the table."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TrackingSurface:
    table_radius: float
    sphere_radius: float
    table_z: float = 0.

    def __post_init__(self):
        if not all(math.isfinite(r) and r > 0 for r in (self.table_radius, self.sphere_radius)):
            raise ValueError('Both tracking radii must be positive, finite millimeter values.')
        if not math.isfinite(self.table_z):
            raise ValueError('Invalid tabletop height.')

    def intersect(self, origin, direction, mode=None):
        """Project onto the selected surface, or try the table first by default."""
        x, y, z = origin
        dx, dy, dz = direction  # Calibrated unit ray.
        if mode != 'sphere' and dz < -1e-6 and z > self.table_z:
            t = (self.table_z-z)/dz
            point = (x+t*dx, y+t*dy, self.table_z)
            if math.hypot(*point[:2]) <= self.table_radius + 1e-8:
                return point, 'table'
        if mode == 'table':
            raise ValueError('Finger ray misses the tabletop disk')

        height = z-self.table_z
        b = x*dx + y*dy + height*dz
        c = x*x + y*y + height*height - self.sphere_radius**2
        discriminant = b*b-c
        if discriminant >= 0:
            root = math.sqrt(discriminant)
            for t in (-b-root, -b+root):
                hit_z = z+t*dz
                if t > 1e-6 and hit_z > self.table_z+1e-6:
                    return (x+t*dx, y+t*dy, hit_z), 'sphere'
        raise ValueError('Finger ray misses the upper sphere' if mode == 'sphere'
                         else 'Finger ray misses the tabletop disk and upper sphere')
