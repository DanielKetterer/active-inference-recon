"""N9: the reflex stream of replay schema 1.0, recorded from an approach through
wind shear (sim/approach.fly_approach). An approach has no mission and no traffic,
so `meta.kind` is "approach", those streams are empty, and `truth` has its own
columns (replay.APPROACH_Q), at 10 Hz. What is filled:

    reflex
        meta     the settings a reader needs: engaging and release levels, the
                 tactical level's precision, the detection limit, the stall
                 margin, the price of losing the aircraft and the habit of going on
        log      50 Hz, one row per look-up: precision, P(the hazard is met within
                 T_h), P(there is a cell), P(margin lost) if it goes on and if it
                 escapes from here, the measured airspeed loss, whether that
                 counts as detected, whether the escape is being flown
        hazards  names of the hazards, maneuver: the activations, each with the two
                 risks of the look-up that chose it
        where    2 Hz: the belief over where the cell's centre is, in bins
        saturation  empty: the approach's step does not report it
    meta.truth   the cell, and its wind on a grid for the page's arrows. Never
                 the agent's.

Recording is read-only: it reads the controller after it has acted and asks it only
for `risks`, which changes nothing. `tests/test_n9_replay.py` flies the same
approach with and without it and requires identical results.
"""

import math

import numpy as np

from aircraft.dynamics6dof import IDX, euler
from config import Config
from interface import replay as R
from reflex.controller import engage_level
from reflex.shear import approach_height
from world.microburst import Microburst

TRUTH_HZ, WHERE_HZ, BIN = 10.0, 2.0, 200.0
GRID_X, GRID_H = 250.0, (15.0, 60.0, 120.0, 180.0, 240.0, 300.0, 360.0)
_r = R._r


class ReflexRecorder:
    """Pass as fly_approach(recorder=...), then `run(out)` gives the run."""

    def __init__(self, cfg=None):
        self.cfg, self.k = cfg or Config(), 0
        self.truth, self.log, self.where, self.chosen, self.rx = [], [], [], [], None

    def every(self, hz):
        return self.k % round(self.cfg.reflex.rate / hz) == 0

    def __call__(self, fl, rx, name):
        """Once per reflex tick, after it has acted and before anything moves."""
        self.rx = rx
        t, s = fl.t, float(fl.s[0])
        self.last = [t, s, float(fl.h[0]), float(fl.Va[0]), float(fl.ratio[0]),
                     float(euler(fl.x[:, IDX["quat"]])[1][0]), float(fl.wind[0, 0]), -float(fl.wind[0, 2])]
        if self.every(TRUTH_HZ):
            self.truth.append(self.last)
        if self.every(WHERE_HZ):
            n = int(rx.belief.centre.max() // BIN) + 1
            p = np.bincount((rx.belief.centre // BIN).astype(int), rx.belief.q[1:], n)
            self.where.append((t, p))
        on, escape = rx.risks(s)
        seen = rx.detector.last
        self.log.append([t, rx.switch.pi, rx.p, rx.belief.p_cell(), on, escape,
                         rx.V - sum(seen) / len(seen) if seen else 0.0, bool(rx.detected), name is not None])
        if name is not None and len(self.chosen) < len(rx.switch.events):      # the look that chose it
            self.chosen.append((float(on), float(escape)))
        self.k += 1

    def run(self, out, scenario, provenance=None):
        cfg, r, rx = self.cfg, self.cfg.reflex, self.rx
        rows = self.truth + ([self.last] if self.last is not self.truth[-1] else [])
        cell = Microburst.at(out["core"], 0.0, cfg, u_max=out["strength"], R=out["radius"])
        x = np.arange(rows[0][1] // GRID_X * GRID_X, cfg.approach.length + GRID_X, GRID_X)
        g = np.array([[(a, 0.0, h) for a in x] for h in GRID_H])
        w = cell.wind(g)
        empty = {s: {k: [] for k in R.COLUMNS[s]} for s in ("score", "belief", "free_energy")}
        return {
            "meta": {"kind": "approach", "scenario": scenario, "seed": out["seed"], "agent": out["agent"],
                     "outcome": "stopped", "t_end": _r(rows[-1][0], 2), "truth_hz": TRUTH_HZ,
                     "ellipse_prob": R.ELLIPSE_PROB, "units": {**R.UNITS, "h": "m", "tail": "m/s", "up": "m/s"},
                     "path": [[_r(a, 0), _r(approach_height(cfg, a), 1)] for a in (rows[0][1], cfg.approach.length)],
                     "truth": {"strength": out["strength"], "radius": out["radius"], "core": out["core"],
                               "lost_margin": bool(out["lost"]), "lowest": _r(out["low"], 4),
                               "wind": [[_r(g[i, j, 0], 0), _r(g[i, j, 2], 0), _r(w[i, j, 0], 2), _r(w[i, j, 2], 2)]
                                        for i in range(len(GRID_H)) for j in range(len(x))]},
                     "provenance": provenance or {}},
            "truth": {k: [v[i] for v in rows] for i, k in enumerate(R.APPROACH_Q)}, "score": empty["score"],
            "mission": {"belief": empty["belief"], "decisions": [], "looks": [], "messages": []},
            "tactical": {"built": False, "rate_hz": R.TACTICAL_HZ, "t": [], "tracks": [], "intent": [],
                         "separation_risk": [], "plans": []},
            "reflex": {
                "built": True, "rate_hz": r.rate,
                "meta": {"engage": _r(engage_level(cfg, rx.switch.theta), 4), "horizon": r.T_h,
                         "release": _r(r.release_ratio * engage_level(cfg, rx.switch.theta), 4),
                         "pi_tactical": r.pi_tactical, "loss_limit": rx.detector.limit,
                         "stall_margin": cfg.limits.stall_margin, "approach_speed": _r(rx.V, 2),
                         "price": rx.price, "habit": r.habit_continue, "bin": BIN},
                "log": {k: [v[i] for v in self.log] for i, k in enumerate(R.REFLEX_Q)},
                "hazards": ["wind shear"], "saturation": [],
                "maneuver": [{"start": _r(e["start"], 2), "end": _r(e["end"], 2), "cause": e["cause"],
                              "maneuver": e["maneuver"], "risk_on": _r(on, 4), "risk_escape": _r(esc, 4)}
                             for e, (on, esc) in zip(out["events"], self.chosen, strict=True)],
                "where": {"t": [_r(t, 2) for t, _ in self.where], "p": [[_r(v, 4) for v in p] for _, p in self.where]}},
            "free_energy": empty["free_energy"]}


def validate(name, run):
    """The reflex stream of a decoded run whose `built` is true."""
    rf = run["reflex"]
    log = rf["log"]
    if not log["t"] or len(rf["where"]["t"]) != len(rf["where"]["p"]):
        raise R.ReplayError(f"{name}.reflex: empty, or the belief's rows and times differ")
    flown = [t for t, on in zip(log["t"], log["flying"]) if on]
    inside = [t for t in log["t"] if any(e["start"] - 1e-6 <= t < e["end"] - 1e-6 for e in rf["maneuver"])]
    if flown != inside:
        raise R.ReplayError(f"{name}.reflex: the maneuvers are not when the log says it flew them")
