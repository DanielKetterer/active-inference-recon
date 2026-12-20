"""Emergency repertoire and maneuver funnels (spec: N9's file, built in N7
under sec. 11 aq). The reflex logic that chooses among them is N9's; this
module only flies them on the 6-DOF model and measures where they go.

Repertoire (spec, Reflex level), each a closed-loop autopilot mode:
    continue      hold the bank, altitude and airspeed at the start (the habit)
    break_left    full power, hold altitude, bank as far as the stall margin
    break_right   allows at the current speed and mass (capped at bank_max);
                  the bank falls as speed bleeds (sec. 11 aq: at MTOW and cruise
                  a 60 deg level turn needs about 118% of available power)
    pull_up       full power, wings level, pitch toward pullup_pitch_max; the
                  load factor is capped at load_factor_max and the stall margin,
                  so it pulls at the maximum the aircraft allows until near the
                  target pitch
    descend       wings level, pitch to descend_pitch, airspeed held by throttle
    shear_escape  full power, wings level, pitch held to shear_pitch

Funnel (spec: "a funnel of trajectories over T_h"): for one maneuver, start
condition (mass, airspeed, altitude) and turbulence intensity, `runs` Monte
Carlo flights start from trim, fly Continue for funnel_warmup seconds in
turbulence (so the start state carries gust response), then fly the maneuver
for funnel_T seconds. Positions are taken relative to each run's start, in
its start-heading frame: along track, cross track (right positive), climb.
At each sample time the funnel holds the mean and covariance (each axis std
floored by funnel_floor) and one simultaneous radius. The build runs are
split in two: the first half fits the mean and covariance, the second half
sets the radius as the funnel_quantile of each run's largest Mahalanobis
distance over the samples (split-conformal calibration; calibrating on the
fitting runs gave 0.94 to 0.98 coverage on fresh runs at a 0.99 target). A trajectory
is inside when its largest distance is at most the radius (N7 test 5).
"""

from dataclasses import dataclass
import math

import numpy as np

from config import Config, G0
from aircraft.dynamics6dof import Dynamics6DOF, IDX, euler, SaturationLog
from aircraft.autopilot import Autopilot, fly
from world.gust3d import BatchDryden

REPERTOIRE = ("continue", "break_left", "break_right", "pull_up", "descend", "shear_escape")


def break_bank(ap, aux):
    """Bank (rad, >= 0) that the stall margin and bank_max allow now."""
    n = np.maximum(ap.n_allow(aux), 1.0)
    return np.minimum(ap.cfg.limits.bank_max, np.arccos(1.0 / n))


def command_fn(name, ap, start):
    """Autopilot command function for fly(). start: dict of arrays phi, h, V
    (the state the maneuver begins from)."""
    sd = ap.cfg.sixdof
    if name == "continue":
        return lambda t, x, aux: {"phi": start["phi"], "h": start["h"], "V": start["V"]}
    if name in ("break_left", "break_right"):
        sgn = -1.0 if name == "break_left" else 1.0    # FRD: positive bank is right
        return lambda t, x, aux: {"phi": sgn * break_bank(ap, aux), "h": start["h"],
                                  "throttle": 1.0}
    if name == "pull_up":
        return lambda t, x, aux: {"phi": 0.0, "theta": sd.pullup_pitch_max, "throttle": 1.0}
    if name == "descend":
        return lambda t, x, aux: {"phi": 0.0, "theta": sd.descend_pitch, "V": start["V"]}
    if name == "shear_escape":
        return lambda t, x, aux: {"phi": 0.0, "theta": sd.shear_pitch, "throttle": 1.0}
    raise ValueError(name)


def relative_track(X, x_start):
    """X (K, n, 18) -> (K, n, 3): along, cross (right), climb from x_start."""
    _, _, psi = euler(x_start[:, IDX["quat"]])
    dN = X[:, :, 0] - x_start[None, :, 0]
    dE = X[:, :, 1] - x_start[None, :, 1]
    c, s = np.cos(psi)[None], np.sin(psi)[None]
    return np.stack([c * dN + s * dE, -s * dN + c * dE,
                     -(X[:, :, 2] - x_start[None, :, 2])], axis=-1)


def fly_maneuver(name, n, *, cfg=None, mass=None, V=None, h=None, intensity="moderate",
                 seed=0, T=None, wind_ned=(0.0, 0.0, 0.0), model=None, ap=None):
    """Fly n Monte Carlo runs of one maneuver. Returns dict with
    t (K,), track (K, n, 3), hist (fly history of the maneuver), log, x_start."""
    cfg = cfg or Config()
    sd = cfg.sixdof
    af = cfg.airframe
    model = model or Dynamics6DOF(cfg)
    mass = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity \
        if mass is None else mass
    V = V or af.v_cruise
    h = cfg.atmosphere.altitude if h is None else h
    T = sd.funnel_T if T is None else T
    model.mass0 = mass
    ap = ap or Autopilot(model)
    dt = cfg.sim.dt_6dof
    rng = np.random.default_rng(seed)
    gusts = BatchDryden(n, cfg, intensity=intensity, V=V, dt=dt, rng=rng)
    trim = model.trim_level(V, mass, h)
    x0 = np.repeat(trim["x"], n, axis=0)
    start = {"phi": np.zeros(n), "h": np.full(n, h), "V": np.full(n, V)}
    ap.n = 0
    x_s, _ = fly(model, ap, x0, command_fn("continue", ap, start), sd.funnel_warmup,
                 wind_ned=wind_ned, gusts=gusts, every=10 ** 9)
    log = SaturationLog(n)
    every = int(round(sd.funnel_dt / dt))
    x_e, hist = fly(model, ap, x_s, command_fn(name, ap, start), T, wind_ned=wind_ned,
                    gusts=gusts, log=log, every=every, t0=0.0)
    return dict(t=hist["t"], track=relative_track(hist["x"], x_s), hist=hist, log=log,
                x_start=x_s, x_end=x_e)


@dataclass
class Funnel:
    name: str
    t: np.ndarray          # (K,)
    mean: np.ndarray       # (K, 3)
    cov: np.ndarray        # (K, 3, 3), floored
    radius: float
    mass: float
    V: float
    intensity: str
    runs: int
    surface_saturated_share: float   # share of build runs with any surface saturation
    throttle_saturated_share: float  # throttle at a limit or rate-limited (expected
                                     # at the start of a full-power maneuver)

    def distances(self, track):
        """Largest Mahalanobis distance per run, track (K, n, 3)."""
        d = track - self.mean[:, None, :]
        inv = np.linalg.inv(self.cov)
        m2 = np.einsum("kni,kij,knj->kn", d, inv, d)
        return np.sqrt(np.max(m2, axis=0))

    def contains(self, track):
        return self.distances(track) <= self.radius

    def to_arrays(self, prefix):
        return {f"{prefix}/t": self.t, f"{prefix}/mean": self.mean, f"{prefix}/cov": self.cov,
                f"{prefix}/meta": np.array([self.radius, self.mass, self.V, self.runs,
                                            self.surface_saturated_share,
                                            self.throttle_saturated_share])}


def build_funnel(name, *, cfg=None, mass=None, V=None, h=None, intensity=None, runs=None,
                 seed=0, model=None, ap=None):
    cfg = cfg or Config()
    sd = cfg.sixdof
    af = cfg.airframe
    intensity = intensity or sd.funnel_turbulence
    runs = runs or sd.funnel_runs
    mass = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity \
        if mass is None else mass
    V = V or af.v_cruise
    out = fly_maneuver(name, runs, cfg=cfg, mass=mass, V=V, h=h, intensity=intensity,
                       seed=seed, model=model, ap=ap)
    tr = out["track"]
    fit, cal = tr[:, : runs // 2], tr[:, runs // 2:]
    mean = fit.mean(axis=1)
    d = fit - mean[:, None, :]
    cov = np.einsum("kni,knj->kij", d, d) / max(fit.shape[1] - 1, 1)
    floor = sd.funnel_floor
    std = np.sqrt(np.clip(np.einsum("kii->ki", cov), 0, None))
    scale = (std + floor) / np.maximum(std, 1e-12)
    # inflate each axis std by the floor, keeping correlations
    cov_f = cov * scale[:, :, None] * scale[:, None, :]
    small = std < 1e-9
    for k, i in zip(*np.nonzero(small)):
        cov_f[k, i, :] = 0.0
        cov_f[k, :, i] = 0.0
        cov_f[k, i, i] = floor ** 2
    log = out["log"]
    surf = ((log.pos_time[:, :3] > 0) | (log.rate_time[:, :3] > 0)).any(axis=1)
    thr = (log.pos_time[:, 3] > 0) | (log.rate_time[:, 3] > 0)
    f = Funnel(name, out["t"], mean, cov_f, 0.0, float(mass), float(V), intensity, runs,
               float(surf.mean()), float(thr.mean()))
    # split-conformal radius: calibrated on runs the mean and covariance never saw,
    # so it is an honest out-of-sample quantile (finite-sample rank correction)
    dc = np.sort(f.distances(cal))
    k = min(len(dc) - 1, int(math.ceil((len(dc) + 1) * sd.funnel_quantile)) - 1)
    f.radius = float(dc[k])
    return f, out
