"""N4: the mission agent. It replaces the N1 to N3 test pilot.

The agent is built from `Scenario.known()` alone and is fed sensor outputs
alone (`observe`). It owns the navigation filter and the search map, flies
the current primitive on its belief, and plans a new one when the current
one ends. It never reads the true state (spec rule 5); `tests/test_n4_*`
checks this statically and at run time.

Commands are bank and measured airspeed. The aircraft's airspeed hold
closes on its own air-data sensor (sec. 11, N4 defaults), so the agent
commands and knows only measured airspeed.
"""

import math

import numpy as np

from config import Config
from estimation.nav_ekf import NavEKF, IB
from estimation.search_map import SearchMap
from mission.guidance import MapCtx, Primitive, NAMES, RETURN
from mission.planner import (Planner, G_of, select, habit_prior, chosen_plan, MODES, TERMS,
                             epistemic_pragmatic)
from mission.search_terms import SearchTerms

TOP_PLANS = 8


class MissionAgent:
    def __init__(self, known, cfg=None, mode="full", decide="sample", seed=0, t0=0.0, *, information="all"):
        assert mode in MODES
        assert decide in ("sample", "mode")
        self.cfg = cfg or Config()
        self.known = dict(known)
        self.mode, self.decide = mode, decide
        self.rng = np.random.default_rng(seed)
        self.ctx = MapCtx(self.known, self.cfg)
        self.ekf = NavEKF(self.ctx.base, t0=t0, cfg=self.cfg)
        self.smap = SearchMap(np.asarray(self.known["intel_prior"]), self.known["cell"], self.cfg)
        self.terms = SearchTerms(self.smap, self.cfg)
        self.planner = Planner(self.ctx, self.terms, self.cfg, information=information)
        self.V_cmd = self.cfg.airframe.v_cruise
        self.prim = None
        self.prim_t0 = 0.0
        self.phi_est = 0.0
        self.psi_meas = None
        self.fuel = 0.0
        self.t = t0
        self.next_gps_vel = 0.0
        self.done = False
        self.decisions = []
        self.looks = []
        self.tail = ()          # the previous plan's remaining primitives (sec. 11 aa)

    # ----------------------------------------------------------- sensing
    def observe(self, t, obs):
        """obs: sensor outputs at t (any may be missing or None):
            air: measured airspeed; heading: measured heading;
            gps: {"position", "velocity"}; flow: body ground velocity;
            landmark: {"position", ...}; camera: {"detect"}; fuel: kg burned."""
        self.t = t
        Vm, pm = obs["air"], obs["heading"]
        self.psi_meas = pm
        self.fuel = obs["fuel"]
        ekf = self.ekf
        if obs.get("gps") is not None:
            ekf.update(t, obs["gps"]["position"], "gps_pos", Vm, pm)
            if t + 1e-9 >= self.next_gps_vel:
                self.next_gps_vel = t + self.cfg.nav.gps_vel_interval
                ekf.update(t, obs["gps"]["velocity"], "gps_vel", Vm, pm)
        if obs.get("flow") is not None:
            ekf.update(t, obs["flow"], "flow", Vm, pm)
        if obs.get("landmark") is not None:
            ekf.update(t, obs["landmark"]["position"], "landmark", Vm, pm)
        if obs.get("camera") is not None:
            ekf.predict_to(t)
            rec = self.smap.update(obs["camera"]["detect"], ekf.m[:2], ekf.P[:2, :2])
            rec.update(t=t, m=ekf.m[:2].copy(), P=ekf.P[:2, :2].copy())
            self.looks.append(rec)
        if t + 1e-9 >= ekf.t + self.cfg.nav.predict_dt:
            ekf.predict_to(t)
        ekf.add_inputs(Vm, pm)

    # ----------------------------------------------------------- belief view
    def view(self):
        """Position (mean, extrapolated to now) and true-heading estimate."""
        m = self.ekf.m
        psi_hat = self.psi_meas - m[IB]
        dt = self.t - self.ekf.t
        V_hat = self.V_cmd / (1.0 + m[5])
        w = np.array([math.cos(-m[IB]) * m[2] - math.sin(-m[IB]) * m[3],
                      math.sin(-m[IB]) * m[2] + math.cos(-m[IB]) * m[3]])
        x = m[0] + dt * (V_hat * math.cos(psi_hat) + w[0])
        y = m[1] + dt * (V_hat * math.sin(psi_hat) + w[1])
        return x, y, psi_hat

    # ----------------------------------------------------------- deciding
    def plan(self, *, moves_left=None):
        self.ekf.predict_to(self.t)
        x, y, psi = self.view()
        options = {} if moves_left is None else {"moves_left": moves_left}
        r = self.planner.evaluate(self.ekf.m, self.ekf.P, x, y, psi, self.phi_est,
                                  self.fuel, self.t, **options)
        gamma = self.cfg.mission.gamma
        lnE = habit_prior(r["plans"], self.tail, self.cfg.mission.commit_bonus)
        rec = {"t": self.t, "x": x, "y": y, "psi": psi, "m": self.ekf.m.copy(),
               "P": self.ekf.P.copy(), "nodes": r["nodes"],
               "time": r["time_tree"] + r["time_terms"], "plans": r["plans"],
               "terms": r["terms"], "rates": r["rates"], "tail_prev": self.tail,
               "lnE": lnE, "picks": {}, "marginals": {}}
        for mode in MODES:
            G = G_of(r["terms"], mode)
            q, marg = select(r["plans"], G, gamma, lnE)
            rec["marginals"][mode] = marg
            rec["picks"][mode] = int(np.argmax(marg))
            if mode == self.mode:
                rec["G"], rec["q"] = G, q
        marg = rec["marginals"][self.mode]
        if self.decide == "mode":
            a = int(np.argmax(marg))
        else:
            a = int(self.rng.choice(len(marg), p=marg / marg.sum()))
        rec["action"] = a
        plan = chosen_plan(r["plans"], rec["q"], a)
        self.tail = tuple(plan[1:])
        rec["plan"] = plan
        top = np.argsort(rec["G"])[:TOP_PLANS]
        T = r["terms"][self.mode]
        rec["top"] = [{"plan": r["plans"][i], "G": float(rec["G"][i]), "q": float(rec["q"][i]),
                       "lnE": float(lnE[i]), **{k: float(T[k][i]) for k in TERMS}}
                      for i in top]
        self.decisions.append(rec)
        self.prim = Primitive(a, self.ctx, x, y, psi)
        self.prim_t0 = self.t
        return rec

    # ----------------------------------------------------------- acting
    def command(self, dt):
        """Bank command, measured-airspeed command, camera on."""
        if self.done:
            return 0.0, self.V_cmd, False
        if self.prim is None:
            self.plan()
        x, y, psi = self.view()
        phi_c, cam, finished = self.prim.command(x, y, psi)
        timeout = self.t - self.prim_t0 > self.cfg.mission.primitive_timeout
        if finished or timeout:
            if self.prim.terminal:
                self.done = True
                return 0.0, self.V_cmd, False
            self.plan()
            phi_c, cam, _ = self.prim.command(x, y, psi)
        a = 1.0 - math.exp(-dt / self.cfg.limits.tau_phi)
        self.phi_est += (phi_c - self.phi_est) * a
        return phi_c, self.V_cmd, cam

    @property
    def current(self):
        return None if self.prim is None else NAMES[self.prim.kind]
