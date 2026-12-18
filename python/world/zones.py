"""N1: jammed zones (polygons), threat zones (circles), landmarks.

All boundaries and locations are known to the agent (spec, Scenario table).
What it does not know is where it is relative to them.
"""

from dataclasses import dataclass, field
import math

import numpy as np


def point_in_polygon(px, py, verts):
    """Even-odd ray casting. verts: (n, 2) array, any winding."""
    inside = False
    n = len(verts)
    for i in range(n):
        x1, y1 = verts[i]
        x2, y2 = verts[(i + 1) % n]
        if (y1 > py) != (y2 > py):
            xc = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
            if px < xc:
                inside = not inside
    return inside


@dataclass
class JammedZone:
    vertices: np.ndarray

    def contains(self, x, y):
        return point_in_polygon(x, y, self.vertices)

    @property
    def centroid(self):
        return self.vertices.mean(axis=0)

    @property
    def across(self):
        """Largest vertex-to-vertex distance."""
        v = self.vertices
        d = np.linalg.norm(v[:, None, :] - v[None, :, :], axis=-1)
        return float(d.max())


@dataclass
class ThreatZone:
    center: np.ndarray
    radius: float

    def contains(self, x, y):
        return math.hypot(x - self.center[0], y - self.center[1]) <= self.radius


@dataclass
class Landmark:
    position: np.ndarray
    name: str = ""


@dataclass
class Zones:
    jammed: list = field(default_factory=list)
    threats: list = field(default_factory=list)
    landmarks: list = field(default_factory=list)

    def gps_available(self, x, y):
        return not any(z.contains(x, y) for z in self.jammed)

    def in_threat(self, x, y):
        return any(z.contains(x, y) for z in self.threats)

    def landmarks_within(self, x, y, rng_m):
        return [lm for lm in self.landmarks
                if math.hypot(x - lm.position[0], y - lm.position[1]) <= rng_m]
