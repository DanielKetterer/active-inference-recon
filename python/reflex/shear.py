"""N9: the wind-shear belief (model sec. 5.4).

Two states, as the spec says: no cell on this approach, or one ahead. "Ahead" is
spread over where the cell is, how strong and how wide (a grid of Oseguera-Bowles
cells on the flight path), because the hazard depends on all three.

What is seen, at the air-data rate, are the two residuals of flight:

    airspeed:  ground speed along the path minus airspeed              (tailwind)
    energy:    hdot + V a / g - V (T - D) / (m g)                      (updraft)

where a is the measured acceleration along the path and T - D comes from the
aircraft's own performance model. Their rates are the spec's airspeed-rate and
specific-energy-rate residuals. Levels are used instead, with an unknown constant
in each (steady wind, airspeed scale error, drag model error), which carries the
same information without differencing noise.

Every hypothesis predicts both residuals; turbulence and sensor noise are what is
left. Turbulence is correlated over about ten seconds, so treating samples as
independent would count each gust dozens of times. Each channel is therefore
whitened by a Kalman filter on [constant, Dryden gust states]. The filter's gains
do not depend on the hypothesis, so one filter serves all of them and the belief
is exact for this model: free energy at the posterior equals surprise.
"""

import math

import numpy as np

from config import Config, G0, turbulence_sigma
from inference.free_energy import logsumexp
from world.microburst import Microburst, U_MAX_SHARE
from world.wind import discretize, dryden_ss


class Whitener:
    """Kalman filter of a scalar residual for many hypotheses at once."""

    def __init__(self, cfg, axis, V, sigma, noise, dt, n):
        A, B, C = dryden_ss(sigma, cfg.atmosphere.dryden_L, V, axis)
        Ad, Qd = discretize(A, B, dt)
        k = len(Ad)
        self.A = np.eye(k + 1)
        self.A[1:, 1:] = Ad
        self.Q = np.zeros((k + 1, k + 1))
        self.Q[1:, 1:] = Qd
        self.H = np.r_[1.0, np.ravel(C)]
        from scipy.linalg import solve_discrete_lyapunov
        self.P = np.zeros((k + 1, k + 1))
        self.P[0, 0] = 20.0 ** 2                    # the constant is unknown
        self.P[1:, 1:] = solve_discrete_lyapunov(Ad, Qd)
        self.R, self.m = noise ** 2, np.zeros((k + 1, n))

    def step(self, r):
        """r (n,): the measurement minus each hypothesis's own wind. Returns
        ln p of it given the past, under each hypothesis."""
        PH = self.P @ self.H
        S = float(self.H @ PH + self.R)
        nu = r - self.H @ self.m
        K = PH / S
        self.m = self.A @ (self.m + K[:, None] * nu)
        P = self.P - np.outer(K, PH)
        self.P = self.A @ (0.5 * (P + P.T)) @ self.A.T + self.Q
        return -0.5 * (nu * nu / S + math.log(2 * math.pi * S))


class ShearBelief:
    def __init__(self, cfg=None, V=50.0, height=None, prior=None, sigma=None):
        """V: approach airspeed. height(s): the path's height at distance s along
        the approach. prior: P(a cell on this approach), from the region above."""
        self.cfg = cfg = cfg or Config()
        r, mb, ap = cfg.reflex, cfg.microburst, cfg.approach
        self.V, self.height = V, height or (lambda s: approach_height(cfg, s))
        c = np.arange(0.0, ap.length + mb.radius + r.shear_spacing / 2, r.shear_spacing)
        g = np.meshgrid(c, r.shear_strengths, r.shear_radii, indexing="ij")
        self.centre, self.strength, self.radius = (a.ravel() for a in g)
        p = r.shear_prior if prior is None else prior
        n = len(self.centre)
        self.ln_prior = np.r_[math.log1p(-p), np.full(n, math.log(p / n))]
        self.ln_q = self.ln_prior.copy()               # [no cell, each cell]
        sigma = turbulence_sigma(cfg, cfg.scenario.turbulence, h=0.0) if sigma is None else sigma
        dt = 1.0 / cfg.sensors.air_rate
        self.noise = residual_noise(cfg, V)
        self.channels = [Whitener(cfg, a, V, sigma, s, dt, n + 1)
                         for a, s in zip(("u", "v"), self.noise)]
        self.first, self.last = self._hazard_stretch()

    def wind(self, s, z):
        """(tailwind, updraft) at distance s, height z under every cell: (2, cells),
        or with s, z of shape (k, 1), (2, k, cells)."""
        mb = self.cfg.microburst
        d = s - self.centre
        u2 = (d / self.radius) ** 2
        shape = np.where(u2 > 1e-8, -np.expm1(-u2) / np.maximum(u2, 1e-8), 1.0)
        lam = self.strength / (U_MAX_SHARE * self.radius)
        a, b = mb.outflow_depth, mb.outflow_depth / mb.depth_ratio
        z = np.maximum(z, 0.0)
        return np.stack([0.5 * lam * shape * d * (np.exp(-z / a) - np.exp(-z / b)),
                         lam * np.exp(-u2) * (a * np.expm1(-z / a) - b * np.expm1(-z / b))])

    def _hazard_stretch(self):
        """For each cell, the first and last distance from which the next f_length
        metres average F at or above the alert level (nan: never)."""
        mb, step = self.cfg.microburst, 25.0
        s = np.arange(-mb.f_length, self.cfg.approach.length + mb.f_length + 2 * step, step)[:, None]
        W, w = self.wind(s, self.height(s))
        F = np.gradient(W, step, axis=0) * self.V / G0 - w / self.V
        cum = np.vstack([np.zeros(F.shape[1]), np.cumsum(0.5 * (F[1:] + F[:-1]), axis=0) * step])
        k = round(mb.f_length / step)
        bad = (cum[k:] - cum[:-k]) / mb.f_length >= mb.f_factor_alert
        starts, some = s[: len(bad), 0], bad.any(axis=0)
        first = np.where(some, starts[bad.argmax(axis=0)], np.nan)
        last = np.where(some, starts[len(bad) - 1 - bad[::-1].argmax(axis=0)], np.nan)
        return first, last

    def update(self, s, z, tailwind, updraft):
        """One air-data sample at distance s and height z. Returns the surprise."""
        W, w = self.wind(s, z)
        ll = self.channels[0].step(tailwind - np.r_[0.0, W]) \
            + self.channels[1].step(updraft - np.r_[0.0, w])
        a = self.ln_q + ll
        ev = logsumexp(a)
        self.ln_q = a - ev
        return -float(ev)

    @property
    def q(self):
        return np.exp(self.ln_q)

    def p_cell(self):
        """P(there is a cell on this approach): the two-state belief."""
        return float(self.q[1:].sum())

    def p_hazard(self, s, T_h=None):
        """P(within T_h the aircraft enters, or is in, a stretch whose next
        kilometre averages F at or above the alert level)."""
        ahead = s + self.V * (self.cfg.reflex.T_h if T_h is None else T_h)
        with np.errstate(invalid="ignore"):
            return float(self.q[1:][(self.first <= ahead) & (self.last >= s)].sum())


def approach_height(cfg, s):
    """Height of the approach path at distance s from its start."""
    ap = cfg.approach
    return ap.end_height + (ap.length - s) * math.tan(ap.glide_slope)


def residual_noise(cfg, V):
    """Std of the two residuals from the sensors alone."""
    s = cfg.sensors
    return (math.hypot(s.airspeed_noise, s.gps_vel_std),
            math.hypot(V * s.inertial_accel_noise / G0, s.gps_vel_std))
