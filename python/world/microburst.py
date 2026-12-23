"""N9: wind-shear cells on the low-altitude approach (model sec. 3.3).

The Oseguera-Bowles analytic downburst (NASA TM-100632, 1988): steady,
axisymmetric, no-slip at the ground, and mass conserving. With r measured from
the cell's axis and z the height above ground,

    u_r = (lambda R^2 / 2 r) (1 - exp(-(r/R)^2)) (exp(-z/z*) - exp(-z/eps))
    w   = -lambda exp(-(r/R)^2) [z* (1 - exp(-z/z*)) - eps (1 - exp(-z/eps))]

The paper fixes z*/eps = 12.5, which puts the strongest outflow at 0.22 z* and
r = 1.121 R, with u_max = 0.2357 lambda R. The cell's strength is given here as
u_max and lambda follows.

World frame: x, y horizontal, z up. Everything is batched over the last axis.
"""

from dataclasses import dataclass
import math

import numpy as np

from config import Config, G0

U_MAX_SHARE = 0.2357            # u_max / (lambda R), Oseguera and Bowles


@dataclass(frozen=True)
class Microburst:
    x: float
    y: float
    u_max: float                # strongest outflow, m/s
    R: float                    # downdraft radius, m
    z_star: float               # outflow depth, m
    eps: float                  # surface layer, m

    @classmethod
    def at(cls, x, y, cfg=None, u_max=None, R=None):
        m = (cfg or Config()).microburst
        return cls(x, y, m.max_outflow if u_max is None else u_max, R or m.radius,
                   m.outflow_depth, m.outflow_depth / m.depth_ratio)

    @property
    def lam(self):
        return self.u_max / (U_MAX_SHARE * self.R)

    def wind(self, p):
        """Wind (wx, wy, wz) in the world frame at points p (..., 3)."""
        p = np.asarray(p, float)
        dx, dy, z = p[..., 0] - self.x, p[..., 1] - self.y, np.maximum(p[..., 2], 0.0)
        s = (dx * dx + dy * dy) / self.R ** 2
        # u_r / r, finite on the axis
        shape = np.where(s > 1e-8, -np.expm1(-s) / np.where(s > 1e-8, s, 1.0), 1.0 - s / 2)
        k = 0.5 * self.lam * shape * (np.exp(-z / self.z_star) - np.exp(-z / self.eps))
        w = -self.lam * np.exp(-s) * (-self.z_star * np.expm1(-z / self.z_star)
                                      + self.eps * np.expm1(-z / self.eps))
        return np.stack([k * dx, k * dy, w], axis=-1)


def f_factor(cell, p, v_ground, V):
    """The F-factor along a path: (dW_x/dt)/g - w/V, with W_x the wind along the
    flight direction (a tailwind is positive) and w the vertical wind. p and
    v_ground (..., 3) are position and ground velocity, V the airspeed.
    Positive F takes energy from the aircraft."""
    p, v = np.asarray(p, float), np.asarray(v_ground, float)
    d = v / np.linalg.norm(v, axis=-1, keepdims=True)
    h = 0.01
    rate = (cell.wind(p + h * v) - cell.wind(p - h * v)) / (2 * h)
    return np.sum(rate * d, axis=-1) / G0 - cell.wind(p)[..., 2] / V


def f_average(cell, x0, y0, z, heading, V, length=None, cfg=None, step=20.0):
    """F averaged over `length` metres of level flight starting at (x0, y0, z):
    the quantity the alert level is defined on (1 km)."""
    length = length or (cfg or Config()).microburst.f_length
    s = np.arange(0.0, length + step / 2, step)
    d = np.array([math.cos(heading), math.sin(heading), 0.0])
    p = np.array([x0, y0, z]) + s[:, None] * d
    f = f_factor(cell, p, np.broadcast_to(V * d, p.shape), V)
    return float(np.trapezoid(f, s) / length)
