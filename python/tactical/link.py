"""N8: the messages between the mission and tactical levels (model sec. 9).

    down   the path of the primitive being flown, the wind estimate, the prices
           (stake, fuel) and a deviation allowance that tightens as fuel runs out
    up     each encounter, where it was met, and what avoiding traffic cost

`TrafficBelief` is the mission level's side: a Gamma belief about the encounter
rate of each region, and the mean cost of an encounter. `MissionTactical` is the
tactical level's side. Both see beliefs and sensor returns only (spec rule 5);
height, attitude and airspeed are taken as known from the aircraft's own
instruments.
"""

import copy
import math

import numpy as np

from aircraft.guidance_height import HeightState, InfeasibleFlight
from config import Config, G0, hazard_price
from estimation.nav_ekf import IB, IK, wind_world
from estimation.traffic_imm import Tracks
from tactical.planner import (CONTINUE, PathReference, TacticalPlanner, command, drag_fuel)


class TrafficBelief:
    """Encounters per second in each region ~ Gamma(a, b), conjugate to a
    Poisson count: a + n after n encounters, b + T after T seconds there. What
    one costs, anywhere, has two parts learned apart (sec. 11 ci): the mean
    deviation and fuel, and the chance of a loss of separation ~ Beta, priced
    by the shared table. A loss is too rare and too dear to average into a
    mean bill."""

    def __init__(self, area, cfg=None):
        self.cfg = cfg or Config()
        tc, n = self.cfg.tactical, self.cfg.encounters.regions
        self.area, self.n = area, n
        self.a = np.full(n * n, tc.encounter_prior_a)
        self.b = np.full(n * n, tc.encounter_prior_b)
        self.dodge, self.n_met = tc.encounter_prior_cost, 1.0
        self.losses = tc.encounter_prior_loss * tc.encounter_prior_loss_n
        self.loss_n = tc.encounter_prior_loss_n
        self.stake = tc.encounter_stake               # of the last engagement

    def region(self, x, y):
        """Region index of points (arrays or numbers), clamped to the area."""
        c, r = (np.clip(np.asarray(v) / self.area * self.n, 0, self.n - 1).astype(int) for v in (x, y))
        return r * self.n + c

    def flew(self, x, y, dt):
        self.b[self.region(x, y)] += dt

    def met(self, x, y):
        self.a[self.region(x, y)] += 1.0
        self.n_met += 1.0
        self.loss_n += 1.0

    def paid(self, dodge, inside, stake):
        """One engagement: its deviation and fuel (nats), the summed peak
        probabilities of having lost separation, and the stake then."""
        self.dodge += dodge
        self.losses += inside
        self.stake = stake

    @property
    def cost(self):
        """Expected nats per encounter."""
        return self.dodge / self.n_met + self.losses / self.loss_n \
            * hazard_price(self.cfg, "loss_of_separation", self.stake)

    def charge_rate(self):
        """Expected avoidance cost per second flown in each region."""
        return self.a / self.b * self.cost


class MissionTactical:
    def __init__(self, mission, cfg=None, seed=0, link=True, mode="full"):
        """mission: the MissionAgent flying. link False: the mission level never
        hears of an encounter and keeps its prior (the ablation's cut arm)."""
        self.cfg, self.mission, self.link, self.mode = cfg or Config(), mission, link, mode
        self.tracks = Tracks(self.cfg)
        self.planner = TacticalPlanner(self.cfg, seed)
        self.belief = TrafficBelief(mission.ctx.n * mission.ctx.cell, self.cfg)
        mission.planner.traffic = self.belief
        self.returns, self.next_t = {}, 0.0
        self.meeting = (-math.inf, 0)                   # last time a track was fresh, count so far
        self.path = None                                # the frozen path while engaged
        self.prim, self.log, self.now, self.met = CONTINUE, [], None, 0

    # ----------------------------------------------------------- down
    def _wind(self):
        w, _ = wind_world(self.mission.ekf.m, self.mission.ekf.P)
        return float(w[0]), float(w[1])

    def _roll_path(self, st, prim, seconds, wind):
        """Fly a copy of the mission's primitive ahead on the belief."""
        g, dt, rows = self.planner.g, self.cfg.tactical.plan_dt, []
        for _ in range(round(seconds / dt)):
            phi = 0.0
            if prim is not None:
                phi, _, done = prim.command(st.x, st.y, st.psi)
                prim = None if done else prim
            try:
                st, _ = g.step(st, phi, st.V, wind, dt, h_c=st.h)
            except InfeasibleFlight:
                st, _ = g.step(st, 0.0, st.V, wind, dt, h_c=st.h)
            rows.append((st.x, st.y, st.psi))
        return rows, st, prim

    def _new_path(self, own, wind):
        tc, V = self.cfg.tactical, self.cfg.airframe.v_cruise / (1.0 + self.mission.ekf.m[IK])
        h = self.cfg.atmosphere.altitude
        st = HeightState(own.x, own.y, V, own.psi, own.phi, own.fuel_burned, h=h)
        rows, end, prim = self._roll_path(st, copy.copy(self.mission.prim), tc.path_ahead, wind)
        return dict(rows=[(own.x, own.y, own.psi)] + rows, end=end, prim=prim, h=h, V=V)

    @staticmethod
    def _ref(p, dt):
        r = np.array(p["rows"])
        return PathReference(r[:, :2], r[:, 2], p["h"], p["V"], dt)

    def allowance(self):
        """Share of the deviation allowance: all of it while the fuel left after
        flying home is at least twice the reserve, tightening below that."""
        ag, cfg = self.mission, self.cfg
        x, y, _ = ag.view()
        V = cfg.airframe.v_cruise / (1.0 + ag.ekf.m[IK])
        home = float(ag.planner._trip_time(x, y, *ag.ctx.base, self._wind(), V))
        spare = ag.ctx.budget - ag.fuel - home * ag.planner.g3.fuel_flow(V, 0.0, cfg.airframe.mass_mtow)
        share = spare / (2.0 * cfg.mission.fuel_reserve * ag.ctx.budget)
        return float(np.clip(share, cfg.tactical.allowance_floor, 1.0)) if math.isfinite(share) \
            else cfg.tactical.allowance_floor

    def prices(self):
        """The stake and the fuel price of the mission's last decision."""
        r = self.mission.decisions[-1]["rates"][self.mission.mode]
        return dict(stake=r["stake"], fuel_price=r["shadow"] / r["ff"])

    # ----------------------------------------------------------- sensing
    def own(self, true_state):
        """The aircraft as it knows itself: position and heading from the
        navigation filter, the rest from its instruments."""
        x, y, psi = self.mission.view()
        s = true_state
        return HeightState(x, y, s.V, psi, s.phi, s.fuel_burned, h=s.h, gamma=s.gamma,
                           i_h=s.i_h, dn=s.dn)

    def observe(self, t, returns, own):
        psi_std = math.sqrt(max(self.mission.ekf.P[IB, IB], 0.0))
        before = set(self.tracks.live)
        updated = self.tracks.observe(t, returns, (own.x, own.y, own.h), own.psi, psi_std)
        for i in (set(self.tracks.live) - before) | set(updated):
            self.returns[i] = self.returns.get(i, 0) + 1
        tc = self.cfg.tactical
        fresh = sum(self.returns[i] >= tc.encounter_returns and t - self.tracks.last[i] <= 3.0
                    for i in self.tracks.live)
        if fresh:
            last, count = self.meeting
            count = count if t - last <= tc.encounter_gap else 0
            for _ in range(fresh - count):
                self.met += 1
                if self.link:
                    self.belief.met(own.x, own.y)
            self.meeting = (t, max(count, fresh))

    # ----------------------------------------------------------- acting
    def _risk(self, own, ref, wind, futures):
        """P(loss) per track if the aircraft just keeps to the path."""
        g, tc, s, rows = self.planner.g, self.cfg.tactical, own, []
        for k in range(round(tc.segment * tc.horizon / tc.plan_dt)):
            phi, V, h = command(CONTINUE, s, ref, self.cfg)
            try:
                s, _ = g.step(s, phi, V, wind, tc.plan_dt, h_c=h)
            except InfeasibleFlight:
                return np.ones(len(futures))
            if (k + 1) % round(1.0 / tc.plan_dt) == 0:
                rows.append((s.x, s.y, s.h))
        p = np.array(rows)
        return np.array([self._inside(p[None], f[:, 1:]).any(1).mean() for f in futures])

    def _inside(self, own, z):
        tc = self.cfg.tactical
        return (((own[..., :2] - z[..., :2]) ** 2).sum(-1) < tc.sep_horizontal ** 2) \
            & (np.abs(own[..., 2] - z[..., 2]) < tc.sep_vertical)

    def act(self, t, dt, own):
        """(bank, true airspeed, height) for this tick, or None while the mission
        level's own command stands, which is unless traffic threatens its path."""
        tc = self.cfg.tactical
        if self.link:
            self.belief.flew(own.x, own.y, dt)
        if t + 1e-9 >= self.next_t:
            self.next_t = t + tc.decision_period
            self._decide(t, own)
        if self.path is None:
            return None
        self._bill(own, dt)
        self.mission.phi_est = own.phi                     # the mission's own bank is not flown
        return command(self.prim, own, self.ref, self.cfg)

    def _decide(self, t, own):
        live, tc = self.tracks.live, self.cfg.tactical
        self.prim = CONTINUE
        if not live and self.path is None:
            return
        wind = self._wind()
        ids = list(live)
        fut = [self.planner.futures(live[i], self.mode == "mli") for i in ids]
        path = self.path or self._new_path(own, wind)
        if self.path is not None:
            along = self.ref.offsets(own.x, own.y)[0]
            if self.ref.s[-1] - along < tc.segment * tc.horizon * path["V"]:
                rows, path["end"], path["prim"] = self._roll_path(path["end"], path["prim"],
                                                                  tc.path_ahead / 2, wind)
                path["rows"] = path["rows"] + rows
        ref = self._ref(path, tc.plan_dt)
        risk = self._risk(own, ref, wind, fut)
        danger = len(risk) and risk.max() >= tc.engage_risk
        if self.path is None:
            if not danger:
                return
            self.path = path
            self.now = dict(t0=t, x=own.x, y=own.y, deviation=0.0, fuel=0.0, inside={},
                            allowance=self.allowance(), last=own, **self.prices())
        self.ref = ref
        e = self.now
        for i, f in zip(ids, fut):
            q = self._inside(np.array([own.x, own.y, own.h]), f[:, 0]).mean()
            e["inside"][i] = max(e["inside"].get(i, 0.0), float(q))
        if danger:
            self.prim, _ = self.planner.decide(own, ref, [live[i] for i in ids], self.mode,
                                               flying=self.prim, stake=e["stake"],
                                               fuel_price=e["fuel_price"], wind=wind,
                                               allowance=e["allowance"])
        elif abs(ref.offsets(own.x, own.y)[1]) < tc.rejoined and abs(own.h - ref.h) < 0.1 * tc.climb_step:
            self._close(t, own)

    # ----------------------------------------------------------- up
    def _bill(self, own, dt):
        """What this tick costs, by the table the planner decides with."""
        e, tc, g = self.now, self.cfg.tactical, self.planner.g
        cross = float(self.ref.offsets(own.x, own.y)[1])
        e["deviation"] += dt / (tc.segment * tc.horizon * e["allowance"] ** 2) * (
            (cross / tc.path_allowance) ** 2 + ((own.h - self.ref.h) / tc.height_allowance) ** 2)
        gam = (own.gamma - e["last"].gamma) / dt if e["last"] is not own else 0.0
        n = (gam * own.V / G0 + math.cos(own.gamma)) / math.cos(own.phi)
        cruise = g.fuel_flow(self.ref.V, 0.0, g.mass(own))
        e["fuel"] += dt * (drag_fuel(g, own, n) - cruise)
        e["last"] = own

    def _close(self, t, own):
        e, g = self.now, self.planner.g
        # progress along the path that the detour did not make, flown later at cruise
        start = float(self.ref.offsets(e["x"], e["y"])[0])
        T = t - e["t0"]
        end = float(self.ref.ahead(start, T))
        short = (end - float(self.ref.offsets(own.x, own.y)[0])) / max((end - start) / max(T, 1e-9), 1.0)
        fuel = max(e["fuel"] + short * g.fuel_flow(self.ref.V, 0.0, g.mass(own)), 0.0)
        loss = hazard_price(self.cfg, "loss_of_separation", e["stake"]) * sum(e["inside"].values())
        report = dict(t0=e["t0"], t1=t, x=e["x"], y=e["y"], deviation=e["deviation"],
                      fuel=e["fuel_price"] * fuel, loss=loss, stake=e["stake"],
                      allowance=e["allowance"], fuel_price=e["fuel_price"],
                      region=int(self.belief.region(e["x"], e["y"])))
        report["cost"] = report["deviation"] + report["fuel"] + report["loss"]
        self.log.append(report)
        if self.link:
            self.belief.paid(report["deviation"] + report["fuel"], sum(e["inside"].values()), e["stake"])
        self.path, self.now, self.prim = None, None, CONTINUE

    def finish(self, t, own):
        """End of the mission: an open engagement is still billed."""
        if self.path is not None:
            self._close(t, own)
