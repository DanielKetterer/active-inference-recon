"""N8: tactical expected free energy (model sec. 7).

A plan is three 10 s segments, each one of nine primitives. Eight change one
thing and otherwise keep to the mission's path; "continue" is the path itself:

    lateral    left or right, at standard or steep bank
    vertical   200 m above or below mission altitude (ruling bh)
    speed      slower or faster

    G = 0.6 (A + S) P(loss of separation) + deviation + fuel - I(intent; returns)

P(loss) comes from sampled futures of each track, the same random numbers for
every plan. The futures switch intent as the tracker believes they do. The
information gain is the mutual information between the intent and the returns
the plan would get; with no return possible under any sample it is exactly 0.

The aircraft is rolled with aircraft/guidance_height.py; a plan that model
refuses is not offered. Height targets are fixed levels, so climbs cannot
stack. In a mission the path and the wind estimate come from the mission
level; an encounter run has a straight path and assumes still air.
"""

from dataclasses import dataclass
import math

import numpy as np

from aircraft.guidance_height import GuidanceWithHeight, InfeasibleFlight
from config import Config, G0, hazard_price
from estimation.traffic_imm import mode_dynamics, transition_matrix
from mission.guidance import _hold, wrap

CONTINUE, LEFT, RIGHT, HARD_LEFT, HARD_RIGHT, CLIMB, DESCEND, SLOW, FAST = range(9)
NAMES = ("continue", "left", "right", "hard left", "hard right", "climb", "descend",
         "slow", "fast")
AGENTS = ("full", "no_info", "mli")


@dataclass(frozen=True)
class Reference:
    """The mission's path: a line, a height and a speed."""
    x: float
    y: float
    psi: float
    h: float
    V: float

    def offsets(self, x, y):
        """Along-track and cross-track (left positive) coordinates."""
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.psi), math.sin(self.psi)
        return c * dx + s * dy, -s * dx + c * dy

    def guide(self, x, y):
        """Heading to hold on the path here, and the cross-track offset."""
        return self.psi, self.offsets(x, y)[1]

    def ahead(self, along, t):
        """Along-track coordinate the path reaches t seconds after `along`."""
        return along + self.V * t


class PathReference:
    """A curved path handed down by the mission level: positions, headings and
    height at fixed intervals, wind already in them. Beyond its end it goes on
    straight. Same interface as Reference."""

    def __init__(self, xy, psi, h, V, dt):
        self.xy, self.head, self.h, self.V, self.dt = np.asarray(xy, float), np.asarray(psi, float), h, V, dt
        d = np.diff(self.xy, axis=0)
        n = np.hypot(d[:, 0], d[:, 1])
        self.s = np.r_[0.0, np.cumsum(n)]
        self.t = dt * np.arange(len(self.xy))
        u = d / np.maximum(n, 1e-9)[:, None]
        self.u = np.vstack([u, u[-1]])                    # unit track, ground frame

    def _nearest(self, x, y):
        return np.argmin((np.asarray(x)[..., None] - self.xy[:, 0]) ** 2
                         + (np.asarray(y)[..., None] - self.xy[:, 1]) ** 2, axis=-1)

    def offsets(self, x, y):
        i = self._nearest(x, y)
        dx, dy = x - self.xy[i, 0], y - self.xy[i, 1]
        ux, uy = self.u[i, 0], self.u[i, 1]
        return self.s[i] + ux * dx + uy * dy, ux * dy - uy * dx

    def guide(self, x, y):
        i = int(self._nearest(x, y))
        ux, uy = self.u[i]
        return float(self.head[i]), float(ux * (y - self.xy[i, 1]) - uy * (x - self.xy[i, 0]))

    def ahead(self, along, t):
        t0 = np.interp(along, self.s, self.t)
        speed = (self.s[-1] - self.s[-2]) / self.dt
        over = max(along - self.s[-1], 0.0)
        t1 = t0 + t
        return np.interp(t1, self.t, self.s) + over + np.maximum(t1 - self.t[-1], 0.0) * speed


def command(prim, s, ref, cfg):
    """(bank, airspeed, height) for one tick. Flown by the planner's rollouts
    and by the aircraft, so the plan is the flight it describes."""
    tc, li, prim = cfg.tactical, cfg.limits, int(prim)
    if prim in (LEFT, RIGHT, HARD_LEFT, HARD_RIGHT):
        bank = li.bank_standard if prim in (LEFT, RIGHT) else li.bank_steep
        phi = bank if prim in (LEFT, HARD_LEFT) else -bank
    else:
        heading, cross = ref.guide(s.x, s.y)
        lean = max(-1.0, min(1.0, cross / tc.path_lookahead))
        phi = _hold(s.psi, heading - lean, li.bank_standard)
    h = ref.h + tc.climb_step * ((prim == CLIMB) - (prim == DESCEND))
    return phi, ref.V + tc.speed_step * ((prim == FAST) - (prim == SLOW)), h


def in_view(cfg, rel_x, rel_y, rel_z, psi):
    """Inside the traffic sensor's range and field of regard (arrays)."""
    s = cfg.sensors
    off = np.arctan2(rel_y, rel_x) - psi
    off = np.abs((off + np.pi) % (2 * np.pi) - np.pi)
    return (rel_x ** 2 + rel_y ** 2 + rel_z ** 2 <= s.traffic_max_range ** 2) \
        & (off <= s.traffic_half_fov)


def drag_fuel(g, s, n):
    """Fuel (kg/s) that pays for drag at load factor n. Drag is the only real
    loss: height and speed are energy kept, not spent. So a plan is charged for
    drag work, and cannot look cheap by descending or slowing within the
    horizon. (guidance_height.py keeps N1's convention of not charging for
    speeding up in level flight, so its burned fuel cannot be used here.)"""
    qS = 0.5 * g.rho * s.V ** 2 * g.S
    D = qS * (g.cdp + g.k_ind * (n * g.mass(s) * G0 / qS) ** 2)
    return D * s.V / g.cfg.propulsion.eta_prop * g.cfg.propulsion.bsfc


class Tree:
    """Every feasible plan from one state. Level k holds the k-th segments:
    `track[k]` is (nodes, seconds, 4) of x, y, h, psi at whole seconds, and
    `parent[k]`, `prim[k]` give each node's prefix."""

    def __init__(self, g, s0, ref, wind=(0.0, 0.0)):
        cfg = g.cfg
        tc = cfg.tactical
        n, per = round(tc.segment / tc.plan_dt), round(1.0 / tc.plan_dt)
        states, self.track, self.parent, self.prim = [(s0, 0.0)], [], [], []
        for _ in range(tc.horizon):
            rows, par, pr, end = [], [], [], []
            for i, (start, used) in enumerate(states):
                for p in range(len(NAMES)):
                    s, row, work = start, [], used
                    try:
                        for k in range(n):
                            phi, V, h = command(p, s, ref, cfg)
                            new, info = g.step(s, phi, V, wind, tc.plan_dt, h_c=h)
                            work += tc.plan_dt * drag_fuel(g, s, info["n"])
                            s = new
                            if (k + 1) % per == 0:
                                row.append((s.x, s.y, s.h, s.psi))
                    except InfeasibleFlight:
                        continue
                    rows.append(row)
                    par.append(i)
                    pr.append(p)
                    end.append((s, work))
            self.track.append(np.array(rows).reshape(-1, round(tc.segment), 4))
            self.parent.append(np.array(par, int))
            self.prim.append(np.array(pr, int))
            states = end
        # what a plan costs in fuel (kg): its drag work, and the distance along
        # the path it leaves to be flown at cruise
        T, along0 = tc.segment * tc.horizon, ref.offsets(s0.x, s0.y)[0]
        end = float(ref.ahead(along0, T))
        self.fuel = np.array([w + g.fuel_flow(ref.V, 0.0, g.mass(s)) * T / (end - along0)
                              * (end - ref.offsets(s.x, s.y)[0]) for s, w in states])
        # node[k][plan]: which node of level k each complete plan passes through
        self.node = [None] * tc.horizon
        idx = np.arange(len(states))
        for k in reversed(range(tc.horizon)):
            self.node[k] = idx
            idx = self.parent[k][idx] if len(idx) else idx
        self.plans = np.stack([self.prim[k][self.node[k]] for k in range(tc.horizon)], 1)


class TacticalPlanner:
    def __init__(self, cfg=None, seed=0):
        self.cfg = cfg or Config()
        self.g = GuidanceWithHeight(self.cfg)
        tc = self.cfg.tactical
        self.T = round(tc.segment * tc.horizon)
        rng = np.random.default_rng([seed, 8001])
        S, M = tc.risk_samples, tc.info_samples
        # fixed numbers: the same for every plan and every decision
        self.u0 = rng.permutation((np.arange(S) + 0.5) / S)
        self.u = rng.random((S, self.T))
        self.e = rng.normal(size=(S, self.T + 1, 6))
        self.ex = rng.normal(size=(4, M, 3 * self.T))
        # looks for the information term: (segment, first second, last second)
        n = round(tc.segment)
        self.looks = [(0, 0, n // 2), (0, n // 2, n)] + [(k, 0, n) for k in range(1, tc.horizon)]
        self.ez = rng.normal(size=(4, M, 3 * len(self.looks)))

    # ------------------------------------------------------------ prediction
    def futures(self, f, likeliest_only=False):
        """Sampled positions of one track, now and each second: (S, T + 1, 3).
        likeliest_only: every sample holds the most probable intent."""
        cfg, S = self.cfg, len(self.u0)
        mode = np.full(S, int(np.argmax(f.mu))) if likeliest_only \
            else np.minimum(np.searchsorted(np.cumsum(f.mu), self.u0), 3)
        L = np.linalg.cholesky(f.P + 1e-9 * np.eye(6))
        x = f.m[mode] + np.einsum("sab,sb->sa", L[mode], self.e[:, 0])
        F, Q = mode_dynamics(cfg, 1.0)
        LQ = np.linalg.cholesky(Q + 1e-9 * np.eye(6))
        cum = np.cumsum(transition_matrix(cfg, 1.0), 1)
        out = np.empty((S, self.T + 1, 3))
        out[:, 0] = x[:, :3]
        for k in range(self.T):
            if not likeliest_only:
                mode = np.minimum((self.u[:, k, None] > cum[mode]).sum(1), 3)
            x = np.einsum("sab,sb->sa", F[mode], x) + np.einsum("sab,sb->sa", LQ[mode], self.e[:, k + 1])
            out[:, k + 1] = x[:, :3]
        return out

    # ------------------------------------------------------------------ terms
    def p_loss(self, tree, s0, fut):
        """P(loss of separation within the horizon) per plan, one track. A
        sample that has already lost it counts the share of the horizon still
        spent inside, so getting out is worth something."""
        tc = self.cfg.tactical
        seg = round(tc.segment)

        def inside(own, z):
            return ((own[..., 0] - z[..., 0]) ** 2 + (own[..., 1] - z[..., 1]) ** 2
                    < tc.sep_horizontal ** 2) & (np.abs(own[..., 2] - z[..., 2]) < tc.sep_vertical)

        now = inside(np.array([s0.x, s0.y, s0.h]), fut[:, 0])
        count = 0
        for k, tr in enumerate(tree.track):
            z = fut[None, :, 1 + k * seg:1 + (k + 1) * seg]
            count = count + inside(tr[:, None, :, :3], z).sum(2)[tree.node[k]]
        return np.where(now, count / self.T, count > 0).mean(1)

    def deviation(self, tree, s0, ref, allowance=1.0):
        """Mean squared distance off the path over the horizon, in allowances.
        Along-track is measured from where the path would have taken the
        aircraft from here: what earlier dodges cost is spent. allowance: the
        share of the configured allowances the mission level grants."""
        tc = self.cfg.tactical
        seg, along0 = round(tc.segment), ref.offsets(s0.x, s0.y)[0]
        total = 0.0
        for k, tr in enumerate(tree.track):
            along, cross = ref.offsets(tr[..., 0], tr[..., 1])
            t = np.arange(1, seg + 1) + k * seg
            d = ((along - ref.ahead(along0, t)) ** 2 + cross ** 2) / tc.path_allowance ** 2 \
                + ((tr[..., 2] - ref.h) / tc.height_allowance) ** 2
            total = total + d.sum(1)[tree.node[k]]
        return total / self.T / allowance ** 2

    def information(self, tree, f):
        """I(intent now; the plan's returns) per plan, in nats, one track.

        Each intent is taken as held. The returns of each stretch of `looks` are
        pooled into one look, at the last second when the intruder is more likely in view than
        not (or its likeliest second), with the noise of as many returns as
        the stretch is expected to give. The first segment has two looks: with
        the velocity still unknown, one cannot settle speed and intent. A look that finds the intruder outside
        the field of regard or range gives no return, which is itself evidence
        where intents disagree about it, and none where every sample of every
        intent is out of view throughout."""
        cfg, tc, sn = self.cfg, self.cfg.tactical, self.cfg.sensors
        K, M, seg, n = len(self.looks), tc.info_samples, round(tc.segment), len(tree.plans)
        T = self.T
        F, Q = mode_dynamics(cfg, 1.0)
        # each intent's path, every second: joint Gaussian over (T, 3)
        mean, cov = np.empty((4, T, 3)), np.empty((4, T, 3, T, 3))
        for i in range(4):
            m, P, Ps, ahead = f.m[i], f.P[i], [], [np.eye(6)]
            for t in range(T):
                m, P = F[i] @ m, F[i] @ P @ F[i].T + Q[i]
                mean[i, t] = m[:3]
                Ps.append(P)
                ahead.append(F[i] @ ahead[-1])
            A = np.array(ahead)
            for t in range(T):
                C = np.einsum("ab,kcb->kac", Ps[t], A[:T - t])[:, :3, :3]
                cov[i, t, :, t:, :] = C.swapaxes(0, 1)
                cov[i, t:, :, t, :] = C.swapaxes(1, 2)
        L = np.linalg.cholesky(cov.reshape(4, 3 * T, 3 * T) + 1e-4 * np.eye(3 * T))
        X = mean[:, None] + np.einsum("jab,jmb->jma", L, self.ex).reshape(4, M, T, 3)

        seen = np.empty((n, 4, M, K), bool)
        when = np.empty((n, K), int)
        R = np.zeros((n, 3 * K, 3 * K))
        Z = np.empty((n, 4, M, 3 * K))
        for k, (level, a, b) in enumerate(self.looks):
            tr, first, long = tree.track[level][:, a:b], level * seg + a, b - a
            at, sl, nodes = tree.node[level], slice(3 * k, 3 * k + 3), np.arange(len(tr))
            x = X[:, :, first:first + long]                         # (4, M, long, 3)
            d = x[None] - tr[:, None, None, :, :3]
            v = in_view(cfg, d[..., 0], d[..., 1], d[..., 2], tr[:, None, None, :, 3])
            share = np.einsum("j,njt->nt", f.mu, v.mean(2))
            half = share >= 0.5
            tau = np.where(half.any(1), long - 1 - np.argmax(half[:, ::-1], 1), np.argmax(share, 1))
            best = share[nodes, tau]
            dz = (f.mu @ mean[:, first + tau].reshape(4, -1)).reshape(-1, 3) - tr[nodes, tau, :3]
            rng = np.linalg.norm(dz, axis=1)
            pd = sn.traffic_pd_near + (sn.traffic_pd_far - sn.traffic_pd_near) \
                * np.clip(rng / sn.traffic_max_range, 0, 1)
            looks = np.maximum(pd * share.sum(1) / np.maximum(best, 1e-9), pd)
            u = dz / rng[:, None]
            r2 = (rng * sn.traffic_bearing_std) ** 2                # both angles are 1 deg
            uu = u[:, :, None] * u[:, None, :]
            Rk = (sn.traffic_range_std ** 2 * uu + r2[:, None, None] * (np.eye(3) - uu)) / looks[:, None, None]
            noise = np.einsum("nab,jmb->njma", np.linalg.cholesky(Rk), self.ez[..., sl])
            xt = np.moveaxis(x[:, :, tau], 2, 0)                    # (nodes, 4, M, 3)
            vt = np.take_along_axis(v, tau[:, None, None, None], 3)[..., 0]
            seen[..., k], R[:, sl, sl] = vt[at], Rk[at]
            Z[..., sl] = (xt + noise)[at]
            when[:, k] = first + tau[at]
        # each plan's looks: which K of the T positions, and their covariance
        tix = np.repeat(when, 3, 1)
        dim = np.tile(np.arange(3), K)
        plan_mean = mean[:, tix, dim].swapaxes(0, 1)                # (n, 4, 3K)
        plan_cov = cov[:, tix[:, :, None], dim[:, None], tix[:, None, :], dim].swapaxes(0, 1)

        info = np.zeros(n)
        some = seen.any((1, 2, 3))
        if not some.any():
            return info
        out = np.log((M - seen.sum(2) + 0.5) / (M + 1.0))               # (n, 4, K): no return
        ll = np.empty((n, 4, M, 4))                                    # sample's intent, then i
        code = (seen * (1 << np.arange(K))).sum(3)
        for c in range(1 << K):
            sel = code == c
            who = np.flatnonzero(sel.any((1, 2)) & some)
            if not len(who):
                continue
            on = [k for k in range(K) if c >> k & 1]
            base = sum((out[who, :, k] for k in range(K) if k not in on), np.zeros((len(who), 4)))
            val = np.broadcast_to(base[:, None, None, :], (len(who), 4, M, 4)).copy()
            if on:
                ix = np.concatenate([np.arange(3 * k, 3 * k + 3) for k in on])
                C = plan_cov[who][:, :, ix[:, None], ix] + R[who][:, None][:, :, ix[:, None], ix]
                Ci, ld = np.linalg.inv(C), np.linalg.slogdet(C)[1]
                d = Z[who][..., ix][:, :, :, None] - plan_mean[who][:, None, None][..., ix]
                y = np.einsum("wjmia,wiab->wjmib", d, Ci)
                val += -0.5 * ((y * d).sum(4) + ld[:, None, None, :])
            pick = sel[who]
            tmp = ll[who]
            tmp[pick] = val[pick]
            ll[who] = tmp
        ll = ll[some]
        with np.errstate(divide="ignore"):
            a = ll + np.log(f.mu)
        top = a.max(3, keepdims=True)
        marg = (top + np.log(np.exp(a - top).sum(3, keepdims=True)))[..., 0]
        own = np.stack([ll[:, j, :, j] for j in range(4)], 1)
        info[some] = np.maximum(((own - marg).mean(2) * f.mu).sum(1), 0.0)
        return info

    # --------------------------------------------------------------- decision
    def evaluate(self, s0, ref, tracks, agent="full", stake=None, fuel_price=None,
                 wind=(0.0, 0.0), allowance=1.0):
        """Terms and G for every plan. tracks: a list of TrafficIMM filters."""
        if agent not in AGENTS:
            raise ValueError(f"unknown agent {agent!r}")
        cfg, tc = self.cfg, self.cfg.tactical
        stake = tc.encounter_stake if stake is None else stake
        fuel_price = tc.fuel_price if fuel_price is None else fuel_price
        tree = Tree(self.g, s0, ref, wind)
        n = len(tree.plans)
        if n == 0:
            return dict(plans=tree.plans, G=np.zeros(0), terms={}, tree=tree)
        loss, info = np.zeros(n), np.zeros(n)
        for f in tracks:
            loss += self.p_loss(tree, s0, self.futures(f, agent == "mli"))
            if agent == "full":
                info += self.information(tree, f)
        fuel = tree.fuel
        same = np.flatnonzero((tree.plans == CONTINUE).all(1))
        base = fuel[same[0]] if len(same) else fuel.min()
        terms = dict(loss=hazard_price(cfg, "loss_of_separation", stake) * loss,
                     deviation=self.deviation(tree, s0, ref, allowance),
                     # speed and height are the mission level's choice, so saving fuel
                     # against its path is no reason to leave it
                     fuel=fuel_price * np.maximum(fuel - base, 0.0), information=-info)
        return dict(plans=tree.plans, terms=terms, G=sum(terms.values()), p_loss=loss, tree=tree)

    def decide(self, s0, ref, tracks, agent="full", flying=None, **kw):
        """The first primitive of the best plan (ties to the earliest, so to
        `continue`), and the evaluation behind it. Plans that begin with the
        primitive being flown get a habit of commit_margin nats, as the mission
        level's do (sec. 11 aa): without it, near-equal plans swap places at
        every decision. G is untouched."""
        r = self.evaluate(s0, ref, tracks, agent, **kw)
        if len(r["G"]) == 0:
            return CONTINUE, r
        habit = self.cfg.tactical.commit_margin * (r["plans"][:, 0] == flying)
        r["best"] = int(np.argmin(np.round(r["G"] - habit, 9)))
        return int(r["plans"][r["best"]][0]), r


def rule_based(s0, ref, tracks, cfg, turning=0):
    """The baseline rule: inside `rule_range` and closing, turn away from the
    nearest track's side at standard bank; otherwise keep to the path.
    turning: the side already committed to (-1, 0, 1). Returns (primitive, side)."""
    near = None
    for f in tracks:
        m = f.moments()[0]
        d = m[:2] - (s0.x, s0.y)
        r = float(np.hypot(*d))
        own = s0.V * math.cos(s0.gamma) * np.array([math.cos(s0.psi), math.sin(s0.psi)])
        if r < cfg.tactical.rule_range and d @ (m[3:5] - own) < 0 and (near is None or r < near[0]):
            near = (r, wrap(math.atan2(d[1], d[0]) - s0.psi))
    if near is None:
        return CONTINUE, 0
    side = turning or (-1 if near[1] >= 0 else 1)
    return (LEFT if side > 0 else RIGHT), side
