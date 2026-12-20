"""N7: body-axis Dryden gusts (u, v, w) for the 6-DOF model, batched.

Sec. 11 at (ruled Dec 20 2026). The 3-DOF model's `wind.DrydenTurbulence`
builds only the horizontal gusts; the vertical gust "arrives with the 6-DOF
model" (wind.py). This module adds it without editing wind.py: it reuses
`dryden_ss` and `discretize` from there, with H_w of the same form as H_v
(MIL-F-8785C, medium/high altitude, L_u = L_v = L_w, sigma_u = sigma_v = sigma_w).

Gusts are applied in body axes (FRD: u forward, v right, w down) through the
air-relative velocity, so they produce real force and moment disturbances
through alpha and beta. Angular gust components (p_g, q_g, r_g) are left out;
`roll_gust_share` puts a number on that choice (model sec. 4.1).

Frozen field: the filters are built at one nominal airspeed. Each run in a
batch has its own independent gust state, started from the stationary
distribution.
"""

import math

import numpy as np
from scipy.linalg import cholesky, solve_discrete_lyapunov

from config import Config, turbulence_sigma, derived
from world.wind import dryden_ss, discretize


class BatchDryden:
    """n independent body-axis gust histories, sampled every dt."""

    def __init__(self, n, cfg=None, intensity="moderate", V=None, dt=0.01, rng=None):
        self.cfg = cfg or Config()
        self.n = n
        self.V = V or self.cfg.airframe.v_cruise
        self.dt = dt
        self.intensity = intensity
        self.rng = rng if rng is not None else np.random.default_rng()
        self.calm = intensity in (None, "calm", "none")
        self.sigma = 0.0 if self.calm else turbulence_sigma(self.cfg, intensity)
        L = self.cfg.atmosphere.dryden_L
        self.models = []
        if self.calm:
            return
        for axis in ("u", "v", "v"):         # w has H_v's form
            A, B, C = dryden_ss(self.sigma, L, self.V, axis)
            Ad, Qd = discretize(A, B, dt)
            Lq = cholesky(Qd + 1e-300 * np.eye(len(Qd)), lower=True)
            P = solve_discrete_lyapunov(Ad, Qd)
            Lp = cholesky(0.5 * (P + P.T), lower=True)
            x0 = self.rng.standard_normal((n, len(Ad))) @ Lp.T
            self.models.append([Ad, Lq, C, x0])

    def step(self):
        """Next gust (n, 3) in body FRD axes, m/s."""
        if self.calm:
            return np.zeros((self.n, 3))
        out = np.empty((self.n, 3))
        for j, m in enumerate(self.models):
            Ad, Lq, C, x = m
            out[:, j] = x @ C[0]
            m[3] = x @ Ad.T + self.rng.standard_normal(x.shape) @ Lq.T
        return out


def roll_gust_share(cfg=None, intensity="moderate"):
    """Order-of-magnitude size of the omitted rolling gust, as a share of
    aileron authority, beside the rolling moment the kept sideslip gust makes.

    p_g PSD (MIL-F-8785C form as given in secondary sources, which differ by
    up to 2x in variance normalization):
        Phi_p = sigma_w^2 / (2 V L) * 0.8 (2 pi L / 4b)^(1/3) / (1 + (4 b w / (pi V))^2)
    integrated over w in [0, inf)."""
    cfg = cfg or Config()
    V = cfg.airframe.v_cruise
    b = cfg.airframe.span
    L = cfg.atmosphere.dryden_L
    s = turbulence_sigma(cfg, intensity)
    var_p = s ** 2 / (2 * V * L) * 0.8 * (2 * math.pi * L / (4 * b)) ** (1 / 3) \
        * math.pi ** 2 * V / (8 * b)
    sigma_p = math.sqrt(var_p)
    ae, li = cfg.aero, cfg.limits
    authority = abs(ae.C_ell_delta_a) * li.aileron_max
    roll_p = abs(ae.C_ell_p) * sigma_p * b / (2 * V)
    roll_beta = abs(ae.C_ell_beta) * s / V
    return {"sigma_p": sigma_p, "Cl_rms_roll_gust": roll_p,
            "Cl_rms_sideslip_gust": roll_beta, "Cl_aileron_authority": authority,
            "roll_gust_share": roll_p / authority,
            "sideslip_gust_share": roll_beta / authority}
