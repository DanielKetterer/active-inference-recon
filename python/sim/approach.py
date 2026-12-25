"""N9: the low-altitude approach on the 6-DOF aircraft, through a wind-shear cell
(rulings cq, cr). Truth and sensor noise live here.

    python -m sim.approach SEED AGENT           # one approach, printed

The path runs along +x from s = 0; the aircraft holds 1.3 stall speed on a 3
degree slope through the N7 autopilot. Many approaches fly as one batch, each in
its own cell; the look-up table (experiments/n9_shear_table.py) uses that.
"""

import math

import numpy as np

from aircraft.autopilot import Autopilot
from aircraft.dynamics6dof import Dynamics6DOF
from aircraft.maneuvers import command_fn
from config import Config, G0
from reflex.shear import approach_height, residual_noise
from world.gust3d import BatchDryden
from world.microburst import U_MAX_SHARE


LEAD_IN = 1500.0             # an approach is joined this far before s = 0, short of any cell's wind


def closure_mass(cfg):
    af = cfg.airframe
    return af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity


def stall_speed(model, mass, h):
    return np.sqrt(2 * mass * G0 / (model.rho(h) * model.S * model.cfg.aero.C_L_max))


def approach_speed(cfg, model=None):
    model = model or Dynamics6DOF(cfg)
    return cfg.approach.speed_ratio * float(stall_speed(model, closure_mass(cfg), 0.0))


class ApproachFlight:
    def __init__(self, cfg, strength, radius, core, start=0.0, seed=0, gusts=None):
        """strength 0: no cell. core: where along the path the cell's axis is. start:
        where each flight begins."""
        self.cfg, self.model = cfg, Dynamics6DOF(cfg)
        self.strength, self.radius, self.core = np.broadcast_arrays(
            *(np.atleast_1d(np.asarray(a, float)) for a in (strength, radius, core)))
        n = len(self.strength)
        self.mass = self.model.mass0 = closure_mass(cfg)
        self.V = approach_speed(cfg, self.model)
        s0 = np.broadcast_to(np.asarray(start, float), n)
        h0 = np.array([approach_height(cfg, s) for s in s0])
        self.x = np.repeat(self.model.trim_level(self.V, self.mass, float(h0.mean()))["x"], n, axis=0)
        self.x[:, 0], self.x[:, 2] = s0, -h0
        self.ap = Autopilot(self.model, Va=self.V, mass=self.mass)
        self.dt, self.t, self.n = cfg.sim.dt_6dof, 0.0, n
        self.gusts = BatchDryden(n, cfg, intensity=gusts, V=self.V, dt=self.dt,
                                 rng=np.random.default_rng([seed, 9501]))
        self.flying, self.fn = None, None
        self._air()
        self.ap.reset(self.x, self.aux)

    def _air(self):
        mb, d = self.cfg.microburst, self.x[:, 0] - self.core
        z = np.maximum(-self.x[:, 2], 0.0)
        u2 = (d / self.radius) ** 2
        shape = np.where(u2 > 1e-8, -np.expm1(-u2) / np.maximum(u2, 1e-8), 1.0)
        lam = self.strength / (U_MAX_SHARE * self.radius)
        a, b = mb.outflow_depth, mb.outflow_depth / mb.depth_ratio
        along = 0.5 * lam * shape * d * (np.exp(-z / a) - np.exp(-z / b))
        up = lam * np.exp(-u2) * (a * np.expm1(-z / a) - b * np.expm1(-z / b))
        self.wind = np.stack([along, 0 * along, -up], -1)              # NED, north along the path
        self.gust = self.gusts.step()
        self.fm = self.model.forces_moments(self.x, self.wind, self.gust)
        self.aux = self.fm[2]
        self.s, self.h, self.Va = self.x[:, 0], -self.x[:, 2], self.aux["Va"]
        self.ratio = self.Va / stall_speed(self.model, self.aux["mass"], self.h)

    def step(self, maneuver=None):
        """dt on the approach path, or on one maneuver begun at the first call that
        names it."""
        if maneuver != self.flying:
            self.flying = maneuver
            self.fn = maneuver and command_fn(maneuver, self.ap, {
                "phi": np.zeros(self.n), "h": self.h.copy(), "V": self.Va.copy()})
        cmd = self.fn(self.t, self.x, self.aux) if self.fn else \
            {"phi": 0.0, "h": approach_height(self.cfg, self.s), "V": self.V}
        u = self.ap.command(self.x, self.aux, cmd, self.dt)
        self.x, _ = self.model.step(self.x, u, self.wind, self.gust, self.dt, fm=self.fm)
        self.t += self.dt
        self._air()

    def residuals(self):
        """The shear belief's two residuals without sensor noise: (tailwind, updraft).
        Acceleration is taken along the air velocity, thrust and drag from the
        aircraft's own performance model. The updraft gives the air path's slope, and
        with it the level part of the airspeed, which the ground speed is held against."""
        ca, cb = np.cos(self.aux["alpha"]), np.cos(self.aux["beta"])
        va = np.stack([ca * cb, np.sin(self.aux["beta"]), np.sin(self.aux["alpha"]) * cb], -1)
        accel = np.sum(self.fm[0] * va, -1) / self.aux["mass"]
        v = np.einsum("nij,nj->ni", self.aux["R"], self.x[:, 3:6])
        climb = -v[:, 2]
        push = self.aux["thrust"] * va[:, 0] - self.aux["CD"] * self.aux["qbar"] * self.model.S
        up = climb + self.Va * accel / G0 - self.Va * push / (self.aux["mass"] * G0)
        return np.hypot(v[:, 0], v[:, 1]) - np.sqrt(np.maximum(self.Va ** 2 - (climb - up) ** 2, 0.0)), up


def fly_approach(seed, agent="full", cfg=None, *, strength=20.0, radius=1000.0, core=3000.0, theta=None,
                 speed_loss=None, prior=None, gusts=None, log=False, table=None, recorder=None):
    """One approach. strength 0 is the benign one: no cell. recorder: called once per
    reflex tick (interface/replay_reflex.py)."""
    from reflex.controller import ShearReflex
    cfg = cfg or Config()
    fl = ApproachFlight(cfg, strength, radius, core, start=-LEAD_IN, seed=seed, gusts=gusts or cfg.scenario.turbulence)
    rx = ShearReflex(agent, cfg, V=fl.V, theta=theta, speed_loss=speed_loss, prior=prior, table=table)
    rng, noise = np.random.default_rng([seed, 9502]), residual_noise(cfg, fl.V)
    scale = rng.uniform(-1, 1) * cfg.sensors.airspeed_scale_max
    air, fast = round(1 / cfg.sensors.air_rate / fl.dt), round(1 / cfg.reflex.rate / fl.dt)
    out = dict(seed=seed, agent=agent, strength=strength, radius=radius, core=core, low=math.inf,
               low_h=math.inf, lost_at=None, peak_p=0.0)
    rows, name, k = [], None, 0
    while fl.s[0] < cfg.approach.length and fl.t < 180.0:
        s, h = float(fl.s[0]), float(fl.h[0])
        if k % air == 0:
            tail, up = (float(v[0]) for v in fl.residuals())
            e = rng.standard_normal(2)
            # the airspeed sensor's error is in both the residual and the speed itself
            err = scale * fl.Va[0] - noise[0] * e[0]
            rx.observe(s, h, tail - err, up + noise[1] * e[1], fl.Va[0] + err)
        if k % fast == 0:
            name = rx.act(fl.t, s)
            if recorder is not None:
                recorder(fl, rx, name)
            ratio = float(fl.ratio[0])
            if ratio < cfg.limits.stall_margin and out["lost_at"] is None:
                out["lost_at"] = s - core
            out["low"], out["low_h"] = min(out["low"], ratio), min(out["low_h"], h)
            out["peak_p"] = max(out["peak_p"], rx.p)
            if log and k % (5 * fast) == 0:
                rows.append(dict(t=fl.t, s=s, h=h, V=float(fl.Va[0]), ratio=ratio, p=rx.p, pi=rx.switch.pi,
                                 cell=rx.belief.p_cell(), flying=name, detected=rx.detected))
        fl.step(name)
        k += 1
    if rx.switch.flying:
        rx.switch.release(fl.t)
    out.update(lost=out["lost_at"] is not None, events=rx.switch.events, t=fl.t, fuel=float(fl.x[0, 17]))
    if log:
        out["log"] = rows
    return out


if __name__ == "__main__":
    import sys
    print(fly_approach(int(sys.argv[1]), sys.argv[2]))
