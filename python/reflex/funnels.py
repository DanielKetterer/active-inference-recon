"""N9: funnels by the state a maneuver starts in (proposed ruling cv).

N7's funnels start from level flight. The reflex often takes over in the middle
of a tactical turn or climb, where the same maneuver goes somewhere else: a break
to the left out of a right bank loses its first two seconds. So the look-up has
four axes: mass, airspeed, starting bank and starting climb rate. Between grid
points means and covariance roots are interpolated linearly; beyond the grid its
edge is used. Banks to the left are the mirror image of banks to the right.

"continue" here is levelling off from the starting state, which is what handing
back amounts to. Built by experiments/n9_funnels.py.
"""

import os

import numpy as np

from aircraft.autopilot import Autopilot, fly
from aircraft.dynamics6dof import Dynamics6DOF
from aircraft.maneuvers import REPERTOIRE, command_fn, relative_track
from config import Config
from world.gust3d import BatchDryden

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "documentation",
                    "results", "n9_funnels.npz")
RISES = (-1, 0, 1)
MIRROR = [REPERTOIRE.index({"break_left": "break_right", "break_right": "break_left"}.get(n, n))
          for n in REPERTOIRE]


def grid_masses(cfg):
    af = cfg.airframe
    lo = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity
    return np.linspace(lo, af.mass_mtow, cfg.reflex.funnel_masses)


def lead_in(cfg, mass, V, bank, rise, n, seed, model=None, ap=None):
    """n flights in turbulence that have been turning at `bank` (positive right)
    and climbing toward `rise` metres above for funnel_lead seconds."""
    model = model or Dynamics6DOF(cfg)
    model.mass0 = mass
    ap = ap or Autopilot(model)
    h, dt = cfg.atmosphere.altitude, cfg.sim.dt_6dof
    gusts = BatchDryden(n, cfg, intensity=cfg.sixdof.funnel_turbulence, V=V, dt=dt,
                        rng=np.random.default_rng(seed))
    x = np.repeat(model.trim_level(V, mass, h)["x"], n, axis=0)
    ap.n = 0
    x, hist = fly(model, ap, x, lambda t, x, aux: {"phi": bank, "h": h + rise, "V": V},
                  cfg.reflex.funnel_lead, gusts=gusts, every=10)
    return model, ap, gusts, x, hist


def fly_from(cfg, name, state, T=None):
    """One maneuver flown from a lead-in. Returns times and tracks (K, n, 3) in the
    start-heading frame: along, right, up."""
    model, ap, gusts, x, _ = state
    aux = model.forces_moments(x, np.zeros(3), np.zeros((len(x), 3)))[2]
    start = {"phi": np.zeros(len(x)), "h": -x[:, 2], "V": aux["Va"]}
    _, hist = fly(model, ap, x, command_fn(name, ap, start), T or cfg.sixdof.funnel_T, gusts=gusts,
                  every=round(cfg.sixdof.funnel_dt / cfg.sim.dt_6dof))
    return hist["t"], relative_track(hist["x"], x)


def climb_rate(hist):
    """Mean climb rate over the last tenth of a second of a lead-in, m/s."""
    return float(-(hist["x"][-1][:, 2] - hist["x"][-2][:, 2]).mean() / (hist["t"][-1] - hist["t"][-2]))


def _corner(axis, v):
    """Lower index and the weight of the upper one; outside the grid, its edge."""
    i = int(np.clip(np.searchsorted(axis, v) - 1, 0, len(axis) - 2))
    return i, float(np.clip((v - axis[i]) / (axis[i + 1] - axis[i]), 0.0, 1.0))


class FunnelGrid:
    def __init__(self, cfg=None, path=PATH):
        self.cfg = cfg = cfg or Config()
        self.masses, self.speeds = grid_masses(cfg), np.array(cfg.reflex.funnel_speeds)
        self.banks = np.array([-1.0, 0.0, 1.0]) * cfg.reflex.funnel_bank
        with np.load(path) as z:
            self.t, mean, cov, self.climbs = z["t"], z["mean"].astype(float), z["cov"].astype(float), z["climbs"]
        # file: (mass, speed, bank 0 or right, rise, maneuver, time, ...)
        flip = np.array([1.0, -1.0, 1.0])
        left = (mean[:, :, 1:][..., MIRROR, :, :] * flip,
                cov[:, :, 1:][..., MIRROR, :, :, :] * np.outer(flip, flip))
        self.mean = np.concatenate([left[0], mean], axis=2)
        self.root = np.linalg.cholesky(np.concatenate([left[1], cov], axis=2))

    def at(self, mass, V, bank=0.0, climb=0.0):
        """(mean, covariance root) of every maneuver, (6, K, 3) and (6, K, 3, 3).
        bank: positive right."""
        c = [_corner(self.masses, mass), _corner(self.speeds, V), _corner(self.banks, bank),
             _corner(self.climbs, climb)]
        box = tuple(slice(i, i + 2) for i, _ in c)
        w = np.ones(())
        for _, b in c:
            w = np.multiply.outer(w, (1.0 - b, b))
        return np.tensordot(w, self.mean[box], 4), np.tensordot(w, self.root[box], 4)
