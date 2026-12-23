"""N4: mission-level expected free energy (model sec. 6, rulings 11 r, s, u).

Every sequence of up to `mission.horizon` primitives is rolled forward on
the belief and scored (nats, lower is better):

    G = - IG_nav - IG_search - U_confirm + C_threat + C_fuel + C_time

    IG_nav     calibration information (w', b, k), summed per planner step
    IG_search  sum over touched cells of I(cell state; the plan's looks)
    U_confirm  pref_confirm * E[# cells crossing confirm_threshold]
    U_detect   pref_detect * expected probability mass found by the plan's
               looks (sec. 11 ad): the same pragmatic goal for every agent
    C_threat   threat price * integral of P(inside any threat zone) dt; the price
               per minute is hazard_price(threat, S), S the mode's own stake
               (P by 256 fixed quasi-Monte Carlo points, sec. 11 x)
    C_fuel     hazard_price(fuel_short) * P(fuel to return + reserve > fuel left)
               + cost_reserve_used * E[share of the reserve used on landing] (sec.
               11 cn): without it every plan below the reserve costs the same
    C_shadow   fuel shadow price (sec. 11 z): lambda * fuel burned by the plan's
               non-Return primitives. lambda, per mode and per decision, is the
               value rate of the last sweep the remaining on-station time
               affords, per kg
    C_timely   timeliness (sec. 11 z): (ln 2 / tau) * S * duration of the
               non-Return primitives, S = value of the sweeps the fuel still
               affords. A stated preference; mission.timeliness switches it off
    C_forfeit  the stake S a plan that returns abandons (sec. 11 ag, pending): the
               value of the sweeps the fuel still affords, 0 when none are.
               Without it Return was the only plan that paid nothing for time
    C_time     cost_time_per_min * duration, only when mission.time_cost is
               'constant' (reproduces N4); 0 otherwise
    V_togo     value to go at the plan's end (sec. 11 v, accepted): the best
               one-cell sweep value reachable with fuel to return, minus the
               time cost of the straight trip and of the sweep itself (sec. 11
               ah; the same rates as above); 0 after Return. A receding-horizon terminal value, not EFE.
               mission.value_to_go switches it off.

epistemic = IG_nav + IG_search; pragmatic = U_confirm + U_detect + V_togo - C_threat
- C_fuel - C_shadow - C_timely - C_forfeit - C_time; G = -(epistemic + pragmatic).

The tree is expanded one depth at a time, all nodes of a depth in one
batched covariance rollout (prefix sharing: 13 + 169 + 2,197 nodes at most;
infeasible primitives are pruned, Return ends a sequence).

Baselines are scored from the same evaluations (spec, Mission level):
    goal_only: drops IG_nav and IG_search; risk still under the predicted P
    ce (certainty-equivalent): P = 0 for scoring. IG is 0, threat and fuel
       risks become indicators at the mean, search terms use a perfectly
       known position.
"""

import math
import time

import numpy as np
from scipy.special import ndtr

from config import Config, hazard_price
from aircraft.guidance3dof import Guidance3DOF
from estimation.nav_ekf import NavParams, wind_world, IB, IK, IW
from mission import rollout as RO
from mission.guidance import (N_PRIM, RETURN, SWEEP, NAMES, PlanState, plan_path_fast)
from mission.search_terms import bucket_of

MODES = ("full", "goal_only", "ce")
TERMS = ("ig_nav", "ig_search", "u_confirm", "u_detect", "v_togo", "c_threat", "c_fuel", "c_shadow",
         "c_timely", "c_forfeit", "c_time")
EPISTEMIC = ("ig_nav", "ig_search")
PRAGMATIC_GAIN = ("u_confirm", "u_detect", "v_togo")
PRAGMATIC_COST = ("c_threat", "c_fuel", "c_shadow", "c_timely", "c_forfeit", "c_time")
# only with a traffic belief attached (N8, model sec. 9)
TRAFFIC_COST = "c_encounter"


class Node:
    __slots__ = ("prim", "parent", "depth", "path", "state", "m", "P", "ig_nav",
                 "threat", "threat_ce", "sweep", "sweep_ce", "terminal", "children",
                 "fuel_eval", "fuel_eval_ce", "used", "used_ce", "duration", "encounter")


def _qmc_normal(n, seed=7):
    """Fixed standard-normal points from scrambled Sobol (common random
    numbers for every plan), equal weights."""
    from scipy.stats import qmc, norm
    u = qmc.Sobol(2, scramble=True, seed=seed).random(n)
    return norm.ppf(u), np.full(n, 1.0 / n)


class Planner:
    def __init__(self, ctx, terms, cfg=None):
        self.cfg = cfg or Config()
        self.ctx, self.terms = ctx, terms
        self.p = NavParams.from_config(self.cfg)
        self.g3 = Guidance3DOF(self.cfg)
        self.gh_xi, self.gh_w = _qmc_normal(self.cfg.mission.threat_qmc_points)
        self.R0 = RO.resolution(self.cfg)
        self.traffic = None                # tactical.link.TrafficBelief, once there is traffic

    # ------------------------------------------------------------ risks
    def _p_threat(self, mu, Pxy):
        """P(inside any threat zone) under N(mu, Pxy), by fixed quasi-Monte
        Carlo points (sec. 11 x). mu (B, 2), Pxy (B, 2, 2). Beliefs more than
        6 sigma from every zone edge are decided without sampling. Also
        returns the indicator at the mean (certainty-equivalent)."""
        ctx = self.ctx
        if len(ctx.threat_r) == 0:
            z = np.zeros(len(mu))
            return z, z
        d2m = ((mu[:, None, :] - ctx.threat_c[None]) ** 2).sum(-1)
        at_mean = (d2m <= ctx.threat_r ** 2).any(-1).astype(float)
        edge = np.sqrt(d2m) - ctx.threat_r                       # (B, n_threats)
        sig = np.sqrt(np.maximum(np.linalg.eigvalsh(Pxy)[:, -1], 0.0))
        far = (edge > 6 * sig[:, None] + 1.0).all(-1)
        deep = (edge < -6 * sig[:, None] - 1.0).any(-1)
        p = np.where(deep, 1.0, 0.0)
        todo = ~(far | deep)
        if todo.any():
            L = np.linalg.cholesky(Pxy[todo] + 1e-9 * np.eye(2))
            pts = mu[todo, None, :] + np.einsum("bij,nj->bni", L, self.gh_xi)
            d2 = ((pts[:, :, None, :] - ctx.threat_c[None, None]) ** 2).sum(-1)
            p[todo] = (d2 <= ctx.threat_r ** 2).any(-1) @ self.gh_w
        return p, at_mean

    def _p_fuel_short(self, x, y, m, P, fuel_burned, mass):
        """P(fuel needed to fly straight to base + reserve > fuel left), under
        the joint belief over position and world wind (sigma points), and the
        certainty-equivalent indicator at the mean."""
        return self._fuel_risk(x, y, m, P, fuel_burned, mass)[:2]

    @staticmethod
    def _reserve_used(mean, sd, reserve):
        """E[clip(Z / reserve, 0, 1)] for a shortfall Z ~ N(mean, sd) (sec. 11 cn)."""
        if sd < 1e-9:
            return min(max(mean / reserve, 0.0), 1.0)

        def above(a):                                        # E[max(Z - a, 0)]
            u = (mean - a) / sd
            return (mean - a) * float(ndtr(u)) + sd * math.exp(-0.5 * u * u) / math.sqrt(2.0 * math.pi)
        return min(max((above(0.0) - above(reserve)) / reserve, 0.0), 1.0)

    def _fuel_risk(self, x, y, m, P, fuel_burned, mass):
        """P(landing short of the reserve), its indicator at the mean, and the
        expected share of the reserve used on landing, likewise twice."""
        cfg, ctx = self.cfg, self.ctx
        reserve = cfg.mission.fuel_reserve * ctx.budget
        left = ctx.budget - fuel_burned
        w, _ = wind_world(m, P)
        b = m[IB]
        c, s = math.cos(b), math.sin(b)
        J = np.zeros((4, 8))
        J[0, 0] = J[1, 1] = 1.0
        J[2:4, IW] = [[c, s], [-s, c]]                       # R(-b)
        J[2:4, IB] = [[-s, c], [-c, -s]] @ m[IW]
        S4 = J @ P @ J.T
        mu = np.array([x, y, w[0], w[1]])
        V = cfg.airframe.v_cruise / (1.0 + m[IK])
        ff = self.g3.fuel_flow(V, 0.0, mass)

        def need(v):
            dx, dy = ctx.base[0] - v[..., 0], ctx.base[1] - v[..., 1]
            dist = np.hypot(dx, dy)
            ux, uy = dx / np.maximum(dist, 1e-9), dy / np.maximum(dist, 1e-9)
            along = v[..., 2] * ux + v[..., 3] * uy
            cross = v[..., 2] * uy - v[..., 3] * ux
            disc = V * V - cross * cross
            vg = np.where(disc > 0, along + np.sqrt(np.maximum(disc, 0.0)), 0.0)
            return np.where(vg > 1.0, dist / np.maximum(vg, 1.0) * ff, 1e9)

        n = 4
        Ls = np.linalg.cholesky(S4 + 1e-9 * np.eye(4)) * math.sqrt(n)
        pts = np.vstack([mu + Ls.T, mu - Ls.T])
        nd = need(pts)
        mean, sd = nd.mean(), nd.std()
        need_mu = float(need(mu))
        ce = float(need_mu + reserve > left)
        used_ce = self._reserve_used(need_mu + reserve - left, 0.0, reserve)
        if mean >= 1e8:
            return 1.0, ce, 1.0, used_ce
        used = self._reserve_used(float(mean) + reserve - left, float(sd), reserve)
        if sd < 1e-9:
            return float(mean + reserve > left), ce, used, used_ce
        return float(ndtr((mean + reserve - left) / sd)), ce, used, used_ce

    # ------------------------------------------------------------ expansion
    def _expand(self, parents, wind, V_hat, b_hat, mass0, actions=None):
        """Children of every parent, rolled out in one batch."""
        kids = []
        for par in parents:
            par.children = []
            for k in (range(N_PRIM) if actions is None else actions[par]):
                path = plan_path_fast(k, par.state, self.ctx, wind, V_hat, b_hat,
                                      self.g3, mass0)
                if not path.feasible or path.duration <= 0:
                    continue
                nd = Node()
                nd.prim, nd.parent, nd.depth, nd.path = k, par, par.depth + 1, path
                nd.state, nd.terminal, nd.duration = path.end, k == RETURN, path.duration
                nd.children = []
                par.children.append(nd)
                kids.append(nd)
        if not kids:
            return kids
        # batch nodes of similar length together, so little work is padding
        kids.sort(key=lambda n: len(n.path.blocks))
        i0 = 0
        while i0 < len(kids):
            n0 = max(len(kids[i0].path.blocks), 1)
            i1 = i0
            while i1 < len(kids) and len(kids[i1].path.blocks) <= 1.25 * n0 + 2:
                i1 += 1
            self._rollout_chunk(kids[i0:i1], mass0)
            i0 = i1
        return kids

    def _rollout_chunk(self, kids, mass0):
        Tm = max(len(n.path.blocks) for n in kids)
        Bk = np.zeros((len(kids), Tm, 8))
        for i, n in enumerate(kids):
            Bk[i, :len(n.path.blocks)] = n.path.blocks
        m0 = np.stack([n.parent.m for n in kids])
        P0 = np.stack([n.parent.P for n in kids])
        V = np.full(len(kids), self.cfg.airframe.v_cruise)          # measured airspeed held
        out = RO.rollout(m0, P0, Bk, V, self.p, R0=self.R0)
        # threat integral over each node's steps
        live = Bk[:, :, 0] > 0
        mu = Bk[:, :, 6:8].reshape(-1, 2)
        pt, pce = self._p_threat(mu, out["P_xy"].reshape(-1, 2, 2))
        pt, pce = pt.reshape(len(kids), Tm), pce.reshape(len(kids), Tm)
        dt = Bk[:, :, 0]
        th = (pt * dt * live).sum(1)
        thc = (pce * dt * live).sum(1)
        meet = np.zeros(len(kids))
        if self.traffic is not None:
            # expected avoidance cost of the regions each path crosses (sec. 9)
            rate = self.traffic.charge_rate()[self.traffic.region(Bk[:, :, 6], Bk[:, :, 7])]
            meet = (rate * dt * live).sum(1)
        for i, n in enumerate(kids):
            n.encounter = float(meet[i])
            n.m, n.P = out["m_end"][i], out["P_end"][i]
            n.ig_nav = float(out["ig_nav"][i])
            n.threat, n.threat_ce = float(th[i]), float(thc[i])
            if n.prim == SWEEP:
                nb = len(n.path.blocks)
                mid = out["P_xy"][i, max(nb // 2 - 1, 0)]
                cell, d = n.path.sweep
                n.sweep = (cell, d, bucket_of(mid, self.cfg))
                n.sweep_ce = (cell, d, -1)
            else:
                n.sweep = n.sweep_ce = None
            # fuel risk: at the start of Return (need from there), else at the end
            if n.terminal:
                src_m, src_P, st = n.parent.m, n.parent.P, n.parent.state
            else:
                src_m, src_P, st = n.m, n.P, n.state
            n.fuel_eval, n.fuel_eval_ce, n.used, n.used_ce = self._fuel_risk(
                st.x, st.y, src_m, src_P, st.fuel, mass0 - st.fuel)

    # ------------------------------------------------------------ decide
    def evaluate(self, m, P, x, y, psi_hat, phi, fuel_burned, t=0.0):
        """Score every plan from the current belief. Returns a dict of plans
        (prim tuples), their terms per mode, and timings."""
        cfg = self.cfg
        t0 = time.perf_counter()
        b_hat, k_hat = m[IB], m[IK]
        wind, _ = wind_world(m, P)
        V_hat = cfg.airframe.v_cruise / (1.0 + k_hat)
        mass0 = cfg.airframe.mass_mtow
        root = Node()
        root.prim, root.parent, root.depth = None, None, 0
        root.state = PlanState(x, y, psi_hat, phi, fuel_burned, t)
        root.m, root.P, root.terminal = m.copy(), P.copy(), False
        frontier, leaves = [root], []
        n_nodes = 0
        for depth in range(cfg.mission.horizon):
            kids = self._expand([n for n in frontier if not n.terminal],
                                (float(wind[0]), float(wind[1])), V_hat, b_hat, mass0)
            n_nodes += len(kids)
            for n in kids:
                if n.terminal or depth == cfg.mission.horizon - 1:
                    leaves.append(n)
            frontier = kids
        # dead ends (no feasible child) are leaves too
        t1 = time.perf_counter()
        plans = []
        for lf in leaves:
            seq, n = [], lf
            while n.parent is not None:
                seq.append(n)
                n = n.parent
            plans.append(seq[::-1])
        wt = (float(wind[0]), float(wind[1]))
        need_values = cfg.mission.value_to_go or cfg.mission.time_cost == "derived"
        values = self._cell_values(P[:2, :2]) if need_values else None
        rates = self.rates(values, x, y, fuel_burned, wt, V_hat, mass0)
        if values is not None:
            values = {k: self._reprice(values[k], rates[k]["stake"]) for k in MODES}
        rows = self._score(plans, values, wt, V_hat, mass0, rates)
        self._last_paths = plans
        t2 = time.perf_counter()
        return {"plans": [tuple(n.prim for n in s) for s in plans], "terms": rows,
                "nodes": n_nodes, "time_tree": t1 - t0, "time_terms": t2 - t1,
                "paths": plans, "rates": rates, "values": values}

    # ------------------------------------------------------------ time cost
    def _trip_time(self, x0, y0, x1, y1, wind, V):
        """Straight-line flight time at airspeed V in the mean wind (inf when
        the wind is faster than V across the track)."""
        dx, dy = x1 - x0, y1 - y0
        dist = np.hypot(dx, dy)
        ux, uy = dx / np.maximum(dist, 1e-9), dy / np.maximum(dist, 1e-9)
        along = wind[0] * ux + wind[1] * uy
        cross = wind[0] * uy - wind[1] * ux
        disc = V * V - cross * cross
        vg = np.where(disc > 0, along + np.sqrt(np.maximum(disc, 0.0)), 0.0)
        return np.where(vg > 1.0, dist / np.maximum(vg, 1.0), np.inf)

    def rates(self, values, x, y, fuel_burned, wind, V_hat, mass0):
        """Per-mode time-cost rates for this decision (sec. 11 z).

        On-station time left: T = (budget - burned - reserve - fuel to fly
        straight home) / ff, and n = T / cell_sweep_time - return_margin_sweeps
        sweeps (fractional, at least 0) are still affordable. With each mode's one-sweep cell values sorted
        down, v_1 >= v_2 >= ...:
            shadow (nats/s) = v_ceil(n) / cell_sweep_time, the marginal sweep
            S (nats)        = v_1 + ... + v_floor(n) + frac(n) v_ceil(n), from
            cells charged for threats at S = 0; the shadow price then uses the
            cells repriced at S (sec. 11 bm)
            timely (nats/s) = ln 2 / tau * S, if mission.timeliness
        The fractional count keeps both continuous as fuel runs out (an
        integer count dropped them to 0 a whole sweep early). Under
        time_cost = 'constant' both are 0 and C_time carries the cost."""
        cfg, ctx = self.cfg, self.ctx
        ff = float(self.g3.fuel_flow(V_hat, 0.0, mass0))
        out = {k: {"shadow": 0.0, "timely": 0.0, "stake": 0.0, "n_affordable": 0,
                   "ff": ff} for k in MODES}
        if cfg.mission.time_cost != "derived":
            assert cfg.mission.time_cost == "constant", cfg.mission.time_cost
            return out
        reserve = cfg.mission.fuel_reserve * ctx.budget
        home = float(self._trip_time(x, y, ctx.base[0], ctx.base[1], wind, V_hat))
        left = ctx.budget - fuel_burned - reserve - ff * home
        t_sw = cfg.scenario.cell_sweep_time
        # one sweep's fuel held back (sec. 11 ag), so Return is free before the reserve line
        n_sw = (max(left / ff / t_sw - cfg.mission.return_margin_sweeps, 0.0)
                if np.isfinite(home) else 0.0)
        for k in MODES:
            v = np.sort(np.maximum(values[k].ravel(), 0.0))[::-1]
            nk = min(n_sw, float(v.size))
            whole = int(math.floor(nk))
            frac = nk - whole
            stake = float(v[:whole].sum()) + (frac * float(v[whole]) if whole < v.size else 0.0)
            marg = int(math.ceil(nk))                  # the marginal sweep, 1-based
            u = np.sort(np.maximum(self._reprice(values[k], stake).ravel(), 0.0))[::-1]
            shadow = float(u[marg - 1]) / t_sw if marg > 0 else 0.0
            timely = (math.log(2.0) / cfg.mission.timeliness_half_life * stake
                      if cfg.mission.timeliness else 0.0)
            out[k].update(shadow=shadow, timely=timely, stake=stake, n_affordable=nk)
        return out

    def _reprice(self, v, stake):
        """Cell values v, charged for threats at S = 0, charged at S = stake
        instead (sec. 11 bm). Unchanged under flat prices and off threats."""
        if not self.cfg.mission.cell_value_threat:
            return v
        extra = (hazard_price(self.cfg, "threat_per_min", stake)
                 - hazard_price(self.cfg, "threat_per_min"))
        return v - extra * (self._threat_share() * self.cfg.scenario.cell_sweep_time / 60.0)

    def _cell_values(self, Pxy):
        """Per-mode one-sweep value of every cell (n, n), for V_togo and the
        stake. Threat exposure is charged at S = 0: the stake is what sets the
        price, so it is computed once from these values and the cells are then
        repriced (`_reprice`, sec. 11 bm)."""
        cfg = self.cfg.mission
        n = self.ctx.n
        bk = bucket_of(Pxy, self.cfg)
        ig, cr, fd = np.zeros((n, n)), np.zeros((n, n)), np.zeros((n, n))
        cr_ce, fd_ce = np.zeros((n, n)), np.zeros((n, n))
        for r in range(n):
            for c in range(n):
                ig[r, c], cr[r, c], fd[r, c] = self.terms.cell_value(c, r, bk)
                _, cr_ce[r, c], fd_ce[r, c] = self.terms.cell_value(c, r, -1)
        goal = cfg.pref_confirm * cr + cfg.pref_detect * fd
        if cfg.cell_value_threat:
            # sec. 11 am: sweeping a cell inside a threat zone costs what a
            # plan inside the horizon would pay for the same exposure
            exposure = self._threat_share() * self.cfg.scenario.cell_sweep_time
            pen = hazard_price(self.cfg, "threat_per_min") * exposure / 60.0
            goal = goal - pen
        else:
            pen = 0.0
        if self.traffic is not None:
            # as for threats: a cell's sweep pays what a plan inside the
            # horizon would pay for the same time in its region
            cs = (np.arange(n) + 0.5) * self.ctx.cell
            CX, CY = np.meshgrid(cs, cs)
            met = self.traffic.charge_rate()[self.traffic.region(CX, CY)] \
                * self.cfg.scenario.cell_sweep_time
            goal, pen = goal - met, pen + met
        return {"full": ig + goal, "goal_only": goal,
                "ce": cfg.pref_confirm * cr_ce + cfg.pref_detect * fd_ce - pen}

    def _threat_share(self):
        """Share of each cell's area inside a threat zone (n, n), on a 7 x 7
        grid of points per cell; computed once per map (sec. 11 am)."""
        if getattr(self, "_tshare", None) is None:
            ctx, n, k = self.ctx, self.ctx.n, 7
            off = (np.arange(k) + 0.5) / k
            sub = (np.arange(n)[:, None] + off[None, :]).ravel() * ctx.cell   # n*k points
            PX, PY = np.meshgrid(sub, sub)                                    # [row, col]
            inside = np.zeros(PX.shape, bool)
            for c, r in ctx.threats:
                inside |= (PX - c[0]) ** 2 + (PY - c[1]) ** 2 <= r * r
            self._tshare = inside.reshape(n, k, n, k).mean(axis=(1, 3))
        return self._tshare

    def _togo(self, plans, values, wind, V_hat, mass0, rates):
        """V_togo per plan and mode (sec. 11 v). The straight trip to the cell
        is charged at the decision's time-cost rate for that mode."""
        cfg, ctx = self.cfg, self.ctx
        n = ctx.n
        cs = (np.arange(n) + 0.5) * ctx.cell
        CX, CY = np.meshgrid(cs, cs)                     # [row, col]
        ff = self.g3.fuel_flow(V_hat, 0.0, mass0)
        reserve = cfg.mission.fuel_reserve * ctx.budget

        def ttime(x0, y0, x1, y1):
            return self._trip_time(x0, y0, x1, y1, wind, V_hat)

        back = ttime(CX, CY, ctx.base[0], ctx.base[1])
        out = {k: np.zeros(len(plans)) for k in MODES}
        if not cfg.mission.value_to_go:
            return out
        for i, seq in enumerate(plans):
            last = seq[-1]
            if last.terminal:
                continue
            st = last.state
            t = ttime(st.x, st.y, CX, CY)
            ok = st.fuel + ff * (t + back) + reserve <= ctx.budget
            mask = np.ones((n, n), bool)
            for s in seq:
                if s.sweep is not None:
                    c, r = s.sweep[0]
                    mask[r, c] = False
            for k in MODES:
                if cfg.mission.time_cost == "constant":
                    per_s = cfg.mission.cost_time_per_min / 60.0
                    t_sw = 0.0                                   # N4 as built
                else:
                    # sec. 11 ah: the promised sweep pays its own time and fuel,
                    # as it would inside the horizon, so deferring it gains nothing
                    t_sw = cfg.scenario.cell_sweep_time if cfg.mission.togo_charges_sweep else 0.0
                    if cfg.mission.timeliness_mode == "discount":
                        per_s = rates[k]["shadow"]
                    else:
                        per_s = rates[k]["shadow"] + rates[k]["timely"]
                if (cfg.mission.time_cost == "derived" and cfg.mission.timeliness
                        and cfg.mission.timeliness_mode == "discount"):
                    # sec. 11 ai: the promised sweep's value is discounted to
                    # when it would be collected
                    t_c = (st.t - seq[0].parent.state.t) + t + t_sw
                    v = values[k] * 2.0 ** (-t_c / cfg.mission.timeliness_half_life) \
                        - per_s * (t + t_sw)
                else:
                    v = values[k] - per_s * (t + t_sw)
                v = np.where(ok & mask, v, -np.inf)
                out[k][i] = max(0.0, float(v.max()))
        return out

    def _score(self, plans, values=None, wind=(0.0, 0.0), V_hat=None, mass0=None,
               rates=None):
        cfg = self.cfg.mission
        if rates is None:
            rates = {k: {"shadow": 0.0, "timely": 0.0} for k in MODES}
        # each mode prices hazards at its own stake (sec. 11 be), as it does time
        c_thr = {k: hazard_price(self.cfg, "threat_per_min", rates[k].get("stake", 0.0))
                 for k in MODES}
        c_short, c_used = hazard_price(self.cfg, "fuel_short"), cfg.cost_reserve_used
        n = len(plans)
        T = {k: {t: np.zeros(n) for t in TERMS} for k in MODES}
        for i, seq in enumerate(plans):
            dur = sum(s.duration for s in seq)
            thr = sum(s.threat for s in seq)
            thr_ce = sum(s.threat_ce for s in seq)
            sw = [s.sweep for s in seq if s.sweep is not None]
            sw_ce = [s.sweep_ce for s in seq if s.sweep_ce is not None]
            igs, cross, found = self.terms.plan_terms(sw)
            ig = sum(s.ig_nav for s in seq)
            _, cross_ce, found_ce = self.terms.plan_terms(sw_ce)
            last = seq[-1]
            ct = cfg.cost_time_per_min * dur / 60.0 if cfg.time_cost == "constant" else 0.0
            # Return's fuel is the reserved fuel home and its flight ends the
            # mission's value, so only the other primitives are charged
            burn = sum(s.state.fuel - s.parent.state.fuel for s in seq if not s.terminal)
            dur_on = sum(s.duration for s in seq if not s.terminal)
            for k in MODES:
                ff = rates[k].get("ff", 1.0)
                T[k]["c_shadow"][i] = rates[k]["shadow"] / ff * burn
                if cfg.timeliness_mode == "rate":
                    T[k]["c_timely"][i] = rates[k]["timely"] * dur_on
                if cfg.return_forfeit and seq[-1].terminal:
                    T[k]["c_forfeit"][i] = rates[k].get("stake", 0.0)
            for k in ("full", "goal_only"):
                T[k]["u_confirm"][i] = cfg.pref_confirm * cross
                T[k]["u_detect"][i] = cfg.pref_detect * found
                T[k]["c_threat"][i] = c_thr[k] * thr / 60.0
                T[k]["c_fuel"][i] = c_short * last.fuel_eval + c_used * last.used
                T[k]["c_time"][i] = ct
            T["full"]["ig_nav"][i] = ig
            T["full"]["ig_search"][i] = igs
            T["ce"]["u_confirm"][i] = cfg.pref_confirm * cross_ce
            T["ce"]["u_detect"][i] = cfg.pref_detect * found_ce
            T["ce"]["c_threat"][i] = c_thr["ce"] * thr_ce / 60.0
            T["ce"]["c_fuel"][i] = c_short * last.fuel_eval_ce + c_used * last.used_ce
            T["ce"]["c_time"][i] = ct
            if cfg.timeliness and cfg.timeliness_mode == "discount" and cfg.time_cost == "derived":
                # sec. 11 ai: search gains lose value with the time they are
                # collected (mean end time of the plan's sweeps), half-life tau
                t0 = seq[0].parent.state.t
                ends = [s.state.t - t0 for s in seq if s.sweep is not None]
                if ends:
                    lost = 1.0 - 2.0 ** (-float(np.mean(ends)) / cfg.timeliness_half_life)
                    for k in MODES:
                        g = T[k]["u_confirm"][i] + T[k]["u_detect"][i] + T[k]["ig_search"][i]
                        T[k]["c_timely"][i] = lost * g
        if self.traffic is not None:
            meet = np.array([sum(s.encounter for s in seq) for seq in plans])
            for k in MODES:
                T[k][TRAFFIC_COST] = meet
        if values is not None:
            tg = self._togo(plans, values, wind, V_hat, mass0, rates)
            for k in MODES:
                T[k]["v_togo"] = tg[k]
        return T


def G_of(terms, mode):
    """Total G for a mode, from its terms (the decomposition is the definition)."""
    T = terms[mode]
    gain = sum(T[k] for k in EPISTEMIC + PRAGMATIC_GAIN)
    cost = sum(T[k] for k in PRAGMATIC_COST)
    if TRAFFIC_COST in T:
        cost = cost + T[TRAFFIC_COST]
    return cost - gain


def epistemic_pragmatic(terms, mode):
    T = terms[mode]
    epi = sum(T[k] for k in EPISTEMIC)
    prag = sum(T[k] for k in PRAGMATIC_GAIN) - sum(T[k] for k in PRAGMATIC_COST)
    if TRAFFIC_COST in T:
        prag = prag - T[TRAFFIC_COST]
    return epi, prag


def select(plans, G, gamma, lnE=None):
    """q(pi) proportional to E(pi) exp(-gamma G(pi)) (sec. 11 aa; E = 1 when
    lnE is None, which is N4), and the action marginal over first
    primitives."""
    a = -gamma * (G - G.min())
    if lnE is not None:
        a = a + lnE
        a = a - a.max()
    q = np.exp(a)
    q /= q.sum()
    marg = np.zeros(N_PRIM)
    for pi, qi in zip(plans, q):
        marg[pi[0]] += qi
    return q, marg


def habit_prior(plans, tail, commit_bonus):
    """ln E per plan (sec. 11 aa): commit_bonus for plans that begin with the
    previous plan's next primitive, 0 otherwise (and 0 everywhere when there
    is no previous plan or it has no next primitive)."""
    lnE = np.zeros(len(plans))
    if tail and commit_bonus != 0.0:
        lnE[[i for i, pi in enumerate(plans) if pi[0] == tail[0]]] = commit_bonus
    return lnE


def chosen_plan(plans, q, action):
    """The most probable plan that begins with the chosen action: its tail is
    the intent carried to the next decision."""
    idx = [i for i, pi in enumerate(plans) if pi[0] == action]
    return plans[max(idx, key=lambda i: q[i])] if idx else (action,)
