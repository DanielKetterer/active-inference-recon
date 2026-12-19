"""N5: the lawnmower baseline (spec: "no model"). It sweeps every cell in a
fixed boustrophedon order, rows taken outward from the base, and ignores
the intel prior, the threats, the jammed zones and its own uncertainty. It
flies the same 13 primitives with the same navigation filter (it needs a
position to know which cell it is in), and turns home when the fuel left at
the mean, after the reserve and the straight trip home, would no longer
cover one more sweep and the trip to it. No expected free energy anywhere:
a decision is a lookup, so it costs microseconds."""

import math

import numpy as np

from estimation.nav_ekf import wind_world
from mission.agent import MissionAgent
from mission.guidance import DIRS, RETURN, SWEEP, Primitive


def boustrophedon(n, base_cr):
    """All cells, rows ordered by distance from the base row, each row
    swept in alternating direction, starting at the base column's side."""
    c0, r0 = base_cr
    rows = sorted(range(n), key=lambda r: (abs(r - r0), r))
    order, left_to_right = [], c0 < n / 2
    for r in rows:
        cols = range(n) if left_to_right else range(n - 1, -1, -1)
        order += [(c, r) for c in cols]
        left_to_right = not left_to_right
    return order


class LawnmowerAgent(MissionAgent):
    label = "lawnmower"

    def __init__(self, known, cfg=None, seed=0, t0=0.0):
        super().__init__(known, cfg, mode="ce", decide="mode", seed=seed, t0=t0)
        self.order = boustrophedon(self.ctx.n, self.ctx.cell_of(*self.ctx.base))
        self.next = 0
        self.swept = set()

    def _target(self):
        while self.next < len(self.order) and self.order[self.next] in self.swept:
            self.next += 1
        return self.order[self.next] if self.next < len(self.order) else None

    def _must_return(self, x, y, target):
        cfg, ctx, pl = self.cfg, self.ctx, self.planner
        w, _ = wind_world(self.ekf.m, self.ekf.P)
        wt = (float(w[0]), float(w[1]))
        V = cfg.airframe.v_cruise
        ff = float(pl.g3.fuel_flow(V, 0.0, cfg.airframe.mass_mtow - self.fuel))
        tx, ty = ctx.center(*target)
        t_go = float(pl._trip_time(x, y, tx, ty, wt, V))
        t_home = float(pl._trip_time(tx, ty, ctx.base[0], ctx.base[1], wt, V))
        need = ff * (t_go + cfg.scenario.cell_sweep_time + t_home)
        left = ctx.budget - self.fuel - cfg.mission.fuel_reserve * ctx.budget
        return not math.isfinite(need) or need > left

    def plan(self):
        self.ekf.predict_to(self.t)
        x, y, psi = self.view()
        here = self.ctx.cell_of(x, y)
        target = self._target()
        if target is None or self._must_return(x, y, target):
            a = RETURN
        elif here == target:
            a = SWEEP
            self.swept.add(target)
        else:
            dc = int(np.sign(target[0] - here[0]))
            dr = int(np.sign(target[1] - here[1]))
            a = DIRS.index((dc, dr))
        marg = np.zeros(13)
        marg[a] = 1.0
        rec = {"t": self.t, "x": x, "y": y, "psi": psi, "m": self.ekf.m.copy(),
               "P": self.ekf.P.copy(), "action": a, "time": 0.0, "target": target,
               "marginals": {"ce": marg, "lawnmower": marg}}
        self.decisions.append(rec)
        self.prim = Primitive(a, self.ctx, x, y, psi)
        self.prim_t0 = self.t
        return rec
