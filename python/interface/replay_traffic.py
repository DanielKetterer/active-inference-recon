"""N8: the tactical stream of replay schema 1.0, recorded from an encounter
(sim/encounter.fly). An encounter has no mission level, so `meta.kind` is
"encounter", the mission, score and free-energy streams are empty, and `truth`
has its own columns (replay.ENCOUNTER_Q). What is filled:

    tactical   what the agent believed and decided.
        meta             names, terms, separation minima, field of regard
        t, own           each sensor sweep (1 Hz): the aircraft as it knows itself
        tracks, intent   per sweep, per track: position, 95% ellipse, where each
                         intent leads over the horizon ("fan"), P(intent)
        separation_risk  per decision: P(loss over the horizon) if the aircraft
                         keeps to its path, and under the plan it chose
        plans            per decision: top plans with every G term, what each
                         agent picks from the same belief
    traffic    truth, 2 Hz: the intruders, distances, whether each is in the
               field of regard. Never the agent's.

Recording is read-only. The recorder scores plans for the agents that are not
flying with planners of its own; `tests/test_n8_replay.py` flies the same
encounter with and without it and requires identical results.
"""

import math

import numpy as np

from config import Config
from estimation.traffic_imm import mode_dynamics
from interface import replay as R
from tactical.agent import MODES
from tactical.planner import (CONTINUE, NAMES, TacticalPlanner, in_view, rule_based)
from world.traffic import separation_lost

INTENTS = ("straight", "left", "right", "vertical")
TERMS = ("loss", "deviation", "fuel", "information")
FAN = tuple(range(5, 31, 5))                    # s ahead, over the planning horizon
TOP = 7
RESOLVED = 0.9                                  # H8.7's threshold (ruling bu)


def _r(x, d):
    return R._r(x, d)


class TrafficRecorder:
    """Pass as fly(recorder=...), then `run(out)` gives the run."""

    def __init__(self, cfg=None, seed=0):
        self.cfg = cfg or Config()
        self.seed, self.planner = seed, TacticalPlanner(self.cfg, seed)
        self.per = round(1.0 / self.cfg.sensors.traffic_rate / self.cfg.sim.dt_3dof)
        self.k, self.next_truth, self.before = 0, 0.0, (0.0, CONTINUE, 0)
        self.truth, self.last, self.sweeps, self.plans = [], None, [], []

    def __call__(self, t, s, w, intruders, agent):
        """Once per tick, after the agent has acted and before anything moves."""
        self.last = (t, s, (float(w[0]), float(w[1])),
                     [(a.pos.copy(), float(np.arctan2(a.velocity[1], a.velocity[0])), a.intent) for a in intruders])
        if t + 1e-6 >= self.next_truth:
            self.next_truth += 1.0 / R.TRUTH_HZ
            self.truth.append(self.last)
        if self.k % self.per == 0:
            self.sweeps.append(self._sweep(t, s, agent))
        self.k += 1
        due, flying, turning = self.before
        if t + 1e-9 >= due:
            self.plans.append(self._decision(t, s, agent, flying, turning))
        self.before = (agent.next_t, agent.prim, agent.turning)

    # ------------------------------------------------------------ belief
    def _sweep(self, t, s, agent):
        rows, mu = [], []
        for i, f in agent.tracks.live.items():
            m, P = f.moments()
            mid, rad = (P[0, 0] + P[1, 1]) / 2, math.hypot((P[0, 0] - P[1, 1]) / 2, P[0, 1])
            F, _ = mode_dynamics(self.cfg, float(FAN[0]))
            fan, x = [], f.m.copy()
            for _ in FAN:
                x = np.einsum("jab,jb->ja", F, x)
                fan.append(x[:, :2].copy())
            rows.append({"id": int(i), "last": _r(agent.tracks.last[i], 2),
                         "x": _r(m[0], 1), "y": _r(m[1], 1), "h": _r(m[2], 1),
                         "major": _r(math.sqrt(R.CHI2_95 * (mid + rad)), 1),
                         "minor": _r(math.sqrt(R.CHI2_95 * max(mid - rad, 0.0)), 1),
                         "tilt": _r(0.5 * math.atan2(2 * P[0, 1], P[0, 0] - P[1, 1]), 3),
                         "fan": [[[_r(q[j, 0], 0), _r(q[j, 1], 0)] for q in fan] for j in range(4)]})
            mu.append([_r(v, 4) for v in f.mu])
        return {"t": _r(t, 2), "own": [_r(s.x, 1), _r(s.y, 1), _r(s.h, 1), _r(s.psi, 3)],
                "tracks": rows, "intent": mu}

    # ---------------------------------------------------------- decisions
    def _plan(self, e, G, i):
        T, tree = e["terms"], e["tree"]
        path = np.concatenate([tr[tree.node[k][i]] for k, tr in enumerate(tree.track)])
        return {"plan": [int(a) for a in e["plans"][i]], "G": _r(G[i], 4), "p_loss": _r(e["p_loss"][i], 4),
                "terms": {k: _r(T[k][i], 4) for k in TERMS},
                "path": [[_r(p[0], 0), _r(p[1], 0)] for p in path[FAN[0] - 1::FAN[0]]]}

    def _decision(self, t, s, agent, flying, turning):
        """One record. Every agent's pick comes from this one belief, under the
        habit of the maneuver being flown, as in the mission stream."""
        live, ref = list(agent.tracks.live.values()), agent.ref
        out = {"t": _r(t, 2), "action": int(agent.prim), "flying": int(flying), "n_plans": 0,
               "chosen": None, "top": [], "picks": {k: {"action": CONTINUE} for k in MODES}}
        risk = {"t": out["t"], "hold": 0.0, "chosen": 0.0}
        if not live:
            return out, risk
        own = agent.last if agent.mode in ("full", "no_info", "mli") else None
        full = own if agent.mode == "full" else self.planner.evaluate(s, ref, live, "full")
        margin = self.cfg.tactical.commit_margin

        def best(G, plans):
            return int(np.argmin(np.round(G - margin * (plans[:, 0] == flying), 9)))
        no_info = dict(full, terms=dict(full["terms"], information=np.zeros(len(full["G"]))))
        no_info["G"] = sum(no_info["terms"].values())
        evals = {"full": full, "no_info": no_info,
                 "mli": own if agent.mode == "mli" else self.planner.evaluate(s, ref, live, "mli")}
        for k, e in evals.items():
            if len(e["G"]):
                i = best(e["G"], e["plans"])
                out["picks"][k] = {"action": int(e["plans"][i][0]), **self._plan(e, e["G"], i)}
        out["picks"]["rule"] = {"action": int(rule_based(s, ref, live, self.cfg, turning)[0])}
        if len(full["G"]):
            stay = np.flatnonzero((full["plans"] == CONTINUE).all(1))
            if len(stay):
                risk["hold"] = _r(full["p_loss"][stay[0]], 4)
        if own is not None and len(own["G"]):
            order = np.argsort(own["G"], kind="stable")[:TOP]
            out["n_plans"] = len(own["G"])
            out["chosen"] = self._plan(own, own["G"], own["best"])
            out["top"] = [self._plan(own, own["G"], i) for i in order]
            risk["chosen"] = out["chosen"]["p_loss"]
        else:                                            # the rule scores nothing
            risk["chosen"] = None
        return out, risk

    # ---------------------------------------------------------------- run
    def run(self, out, scenario, provenance=None):
        cfg, tc, sn = self.cfg, self.cfg.tactical, self.cfg.sensors
        rows = self.truth + ([self.last] if self.last is not self.truth[-1] else [])
        col = {k: [getattr(s, k) for _, s, _, _ in rows] for k in ("x", "y", "h", "psi", "phi", "V")}
        truth = {"t": [r[0] for r in rows], **col, "wx": [r[2][0] for r in rows], "wy": [r[2][1] for r in rows]}
        traffic = {"t": [_r(r[0], 2) for r in rows], "intruders": []}
        for j in range(len(rows[0][3])):
            d = [r[3][j][0] - (r[1].x, r[1].y, r[1].h) for r in rows]
            traffic["intruders"].append({
                "x": [_r(r[3][j][0][0], 1) for r in rows], "y": [_r(r[3][j][0][1], 1) for r in rows],
                "h": [_r(r[3][j][0][2], 1) for r in rows], "psi": [_r(r[3][j][1], 3) for r in rows],
                "intent": [int(r[3][j][2]) for r in rows],
                "distance": [_r(np.hypot(v[0], v[1]), 1) for v in d], "above": [_r(v[2], 1) for v in d],
                "in_view": [bool(in_view(cfg, v[0], v[1], v[2], r[1].psi)) for v, r in zip(d, rows)],
                "too_close": [bool(separation_lost(cfg, v)) for v in d]})
        empty = {s: {k: [] for k in R.COLUMNS[s]} for s in ("score", "belief", "free_energy")}
        return {
            "meta": {"kind": "encounter", "scenario": scenario, "seed": self.seed, "agent": out["mode"],
                     "outcome": "stopped", "t_end": truth["t"][-1], "truth_hz": R.TRUTH_HZ,
                     "ellipse_prob": R.ELLIPSE_PROB, "units": {**R.UNITS, "h": "m"},
                     "truth": {"lost_separation": bool(out["lost"]), "deviation": _r(out["deviation"], 1)},
                     "provenance": provenance or {}},
            "truth": truth, "score": empty["score"], "traffic": traffic,
            "mission": {"belief": empty["belief"], "decisions": [], "looks": [], "messages": []},
            "tactical": {
                "built": True, "rate_hz": R.TACTICAL_HZ,
                "meta": {"names": list(NAMES), "intents": list(INTENTS), "terms": list(TERMS),
                         "horizon": tc.segment * tc.horizon, "segment": tc.segment, "fan": list(FAN),
                         "sep_horizontal": tc.sep_horizontal, "sep_vertical": tc.sep_vertical,
                         "half_fov": _r(sn.traffic_half_fov, 4), "max_range": sn.traffic_max_range,
                         "rule_range": tc.rule_range, "resolved": RESOLVED},
                "t": [v["t"] for v in self.sweeps], "own": [v["own"] for v in self.sweeps],
                "tracks": [v["tracks"] for v in self.sweeps], "intent": [v["intent"] for v in self.sweeps],
                "separation_risk": [r for _, r in self.plans], "plans": [p for p, _ in self.plans]},
            "reflex": {"built": False, "rate_hz": R.REFLEX_HZ, "t": [], "precision": [], "hazards": [],
                       "maneuver": [], "saturation": []},
            "free_energy": empty["free_energy"]}


def validate(name, run):
    """The tactical stream of a decoded run whose `built` is true."""
    tac, tr = run["tactical"], run.get("traffic")
    n = len(tac["t"])
    if not n or any(len(tac[k]) != n for k in ("own", "tracks", "intent")):
        raise R.ReplayError(f"{name}.tactical: one row per sweep expected")
    if any(len(a) != len(b) for a, b in zip(tac["tracks"], tac["intent"])):
        raise R.ReplayError(f"{name}.tactical: a track without its intent")
    if [p["t"] for p in tac["plans"]] != [r["t"] for r in tac["separation_risk"]]:
        raise R.ReplayError(f"{name}.tactical: plans and risks differ in time")
    for t in (tac["t"], [p["t"] for p in tac["plans"]]):
        if t != sorted(t):
            raise R.ReplayError(f"{name}.tactical: time runs backwards")
    if tr is None or any(len(c) != len(tr["t"]) for a in tr["intruders"] for c in a.values()):
        raise R.ReplayError(f"{name}.traffic: missing, or columns differ in length")
