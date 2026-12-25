"""N6: replay schema 1.0, writer and reader (spec, Visualization and replay).

One JSON file per scene:

    {"schema": "1.0", "scene": {...}, "runs": {"full": run, "ce": run}}

A run holds one stream per level, each at that level's own rate, all on one
clock (seconds of simulation time, column `t`):

    meta         scenario as the agent knows it, settings, units, provenance,
                 plus `truth`: what the agent was not told
    truth        2 Hz (and the last tick): true pose, wind, fuel left, GPS
                 availability, threat dwell
    score        1 Hz: true position error. Scoring only, never the agent's
    mission      belief: the navigation belief at the mission log's 1 Hz
                 decisions: one record per decision: belief mean and
                 covariance, top plans with every G term, each agent's pick
                 from the same evaluation, how many looks the map had seen
                 looks: one record per camera look: the cells it changed
                 messages: inter-level messages (none until N8)
    tactical     tracks, intent, separation risk and plans of an encounter
                 (interface/replay_traffic.py); empty, with `built` false, in
                 flights without other traffic
    traffic      only where tactical is built: the true intruders
    reflex       precision, hazard probabilities and maneuvers of an approach through
                 wind shear (interface/replay_reflex.py); empty, with `built`
                 false, elsewhere
    free_energy  per update of every belief: F, complexity, accuracy, surprise

The page plays this file back and computes nothing (spec rule), so any
quantity it shows (sigma, ellipse axes, wind direction spread) is a column
here, computed in Python.

Recording is read-only. `Recorder` is handed the truth by `fly_mission`
once per tick, before the agent observes it, and copies numbers out. It
calls nothing on the agent, the filter or the planner while the mission
flies; belief, decisions, looks and free energy are read from logs the
mission already keeps. `tests/test_n6_replay.py` flies the same mission with
and without it and requires identical results.

Columns are stored as integers in units of 1/q, as differences where that is
shorter: a 5 h mission at 2 Hz stays a few MB. Decoding is value = int / q
in both languages, so Python and the browser hold the same double.
"""

import json
import math
import os

import numpy as np

from config import hazard_price
from mission.guidance import NAMES, SHORT
from mission.planner import (G_of, MODES, PRAGMATIC_COST, PRAGMATIC_GAIN, EPISTEMIC, TERMS,
                             select)

SCHEMA = "1.0"
TRUTH_HZ, TACTICAL_HZ, REFLEX_HZ = 2.0, 1.0, 50.0
ELLIPSE_PROB = 0.95
CHI2_95 = -2.0 * math.log(1.0 - ELLIPSE_PROB)          # 2 degrees of freedom, exact
FE_KINDS = ("gps_pos", "gps_vel", "flow", "landmark", "camera")
STREAMS = ("truth", "score", "mission", "tactical", "reflex", "free_energy")
MODES_LOGGED = MODES

# column -> q (stored resolution 1/q): one digit finer than the page shows
TRUTH_Q = {"t": 100, "x": 10, "y": 10, "psi": 1000, "phi": 1000, "V": 100, "wx": 100, "wy": 100,
           "fuel_left": 100, "gps_up": 0, "in_threat": 0, "dwell": 10}
SCORE_Q = {"t": 100, "err": 100}
BELIEF_Q = {"t": 100, "x": 10, "y": 10, "xx": 100, "xy": 100, "yy": 100, "sigma": 100,
            "major": 10, "minor": 10, "tilt": 1000, "wx": 100, "wy": 100, "wspeed": 100,
            "wdir": 1000, "wdir_sd": 1000, "wspeed_sd": 100, "bias_deg": 1000, "bias_sd_deg": 1000}
FE_Q = {"t": 100, "kind": 1, "F": 1000, "complexity": 1000, "accuracy": 1000, "surprise": 1000}
# an encounter on its own (N8): it has a height, and no mission
ENCOUNTER_Q = {"t": 100, "x": 10, "y": 10, "h": 10, "psi": 1000, "phi": 1000, "V": 100, "wx": 100, "wy": 100}
# an approach through wind shear (N9): side on, x along the path, winds along it and up
APPROACH_Q = {"t": 100, "x": 10, "h": 10, "V": 100, "ratio": 1000, "pitch": 1000, "tail": 100, "up": 100}
REFLEX_Q = {"t": 100, "precision": 1000, "p_hazard": 10000, "p_cell": 10000, "risk_on": 10000,
            "risk_escape": 10000, "loss": 100, "detected": 0, "flying": 0}
COLUMNS = {"approach": APPROACH_Q, "reflex": REFLEX_Q, "truth": TRUTH_Q, "score": SCORE_Q, "belief": BELIEF_Q, "free_energy": FE_Q,
           "encounter": ENCOUNTER_Q}
UNITS = {"t": "s", "x": "m", "y": "m", "psi": "rad", "phi": "rad", "V": "m/s", "wx": "m/s",
         "wy": "m/s", "fuel_left": "kg", "dwell": "s", "err": "m", "xx": "m^2", "xy": "m^2",
         "yy": "m^2", "sigma": "m", "major": "m", "minor": "m", "tilt": "rad", "wspeed": "m/s",
         "wdir": "rad", "wdir_sd": "rad", "wspeed_sd": "m/s", "bias_deg": "deg",
         "bias_sd_deg": "deg", "F": "nats", "complexity": "nats", "accuracy": "nats",
         "surprise": "nats", "G": "nats"}


class ReplayError(ValueError):
    pass


# --------------------------------------------------------------- columns
def encode(values, q):
    """q = 0: booleans, stored as the first value and the indices where it
    flips. Else integers in 1/q: a constant, plain values, or differences,
    whichever prints shorter."""
    n = len(values)
    if q == 0:
        v = [bool(x) for x in values]
        return {"n": n, "first": v[0] if v else False,
                "flips": [i for i in range(1, n) if v[i] != v[i - 1]]}
    a = np.asarray(values, float)
    if not np.isfinite(a).all():
        raise ReplayError("non-finite value in a column")
    k = np.rint(a * q).astype(np.int64)
    if n and (k == k[0]).all():
        return {"q": q, "n": n, "const": int(k[0])}
    plain, diff = k.tolist(), np.diff(k, prepend=0).tolist()
    if len(json.dumps(diff)) < len(json.dumps(plain)):
        return {"q": q, "diff": diff}
    return {"q": q, "v": plain}


def decode(col):
    if "flips" in col:
        out, v, flips = [], col["first"], set(col["flips"])
        for i in range(col["n"]):
            v = (not v) if i in flips else v
            out.append(v)
        return out
    q = col["q"]
    if "const" in col:
        return [col["const"] / q] * col["n"]
    if "diff" in col:
        return [k / q for k in np.cumsum(np.array(col["diff"], dtype=np.int64)).tolist()]
    return [k / q for k in col["v"]]


def _r(x, digits):
    v = round(float(x), digits)
    if not math.isfinite(v):
        raise ReplayError("non-finite value in a record")
    return v + 0.0                                          # no negative zero


# -------------------------------------------------------------- recording
class Recorder:
    """Pass as fly_mission(recorder=...), then `run(out)` gives the run.

    Called once per tick with (t, truth state, true wind). It keeps a
    sample every 0.5 s and always the last tick."""

    def __init__(self, sc, dt=0.1):
        self.sc, self.dt = sc, dt
        self.rows, self.last = [], None
        self.next_t, self.dwell, self._inside = 0.0, 0.0, False

    def __call__(self, t, s, w):
        if self._inside:                    # the tick just flown was inside
            self.dwell += self.dt
        self._inside = bool(self.sc.zones.in_threat(s.x, s.y))
        self.last = (t, s.x, s.y, s.psi, s.phi, s.V, float(w[0]), float(w[1]),
                     self.sc.fuel_budget - s.fuel_burned,
                     bool(self.sc.zones.gps_available(s.x, s.y)), self._inside, self.dwell)
        if t + 1e-6 >= self.next_t:         # t is a running sum; 1e-9 slips after an hour
            self.next_t += 1.0 / TRUTH_HZ
            self.rows.append(self.last)

    def run(self, out, seed, decide, provenance=None):
        rows = self.rows + ([self.last] if self.last is not self.rows[-1] else [])
        truth = {k: [r[i] for r in rows] for i, k in enumerate(TRUTH_Q)}
        return {"meta": _meta(out, seed, decide, provenance or {}), "truth": truth,
                "score": _score_stream(out),
                "mission": {"belief": _belief(out),
                            "decisions": [_decision(d, out) for d in out["decisions"]],
                            "looks": _looks(out), "messages": []},
                "tactical": {"built": False, "rate_hz": TACTICAL_HZ, "t": [], "tracks": [],
                             "intent": [], "separation_risk": [], "plans": []},
                "reflex": {"built": False, "rate_hz": REFLEX_HZ, "t": [], "precision": [],
                           "hazards": [], "maneuver": [], "saturation": []},
                "free_energy": _free_energy(out)}


def _meta(out, seed, decide, provenance):
    sc, ag = out["scenario"], out["agent"]
    known, m = sc.known(), ag.cfg.mission
    return {"scenario": sc.name, "seed": seed, "agent": out["mode"], "decide": decide,
            "outcome": out["outcome"], "t_end": _r(out["t_end"], 2),
            "area": known["area"], "cell": known["cell"], "base": known["base"].tolist(),
            "jammed": [z.tolist() for z in known["jammed"]],
            "threats": [[*c.tolist(), float(r)] for c, r in known["threats"]],
            "landmarks": [p.tolist() for p in known["landmarks"]],
            "prior": np.round(known["intel_prior"], 4).tolist(),
            "fuel_budget": _r(sc.fuel_budget, 2),
            "fuel_reserve": _r(m.fuel_reserve * sc.fuel_budget, 2),
            "gamma": m.gamma, "commit_bonus": m.commit_bonus, "horizon": m.horizon,
            "cruise_measured": ag.cfg.airframe.v_cruise,
            "ellipse_prob": ELLIPSE_PROB, "truth_hz": TRUTH_HZ,
            "names": list(NAMES), "short": list(SHORT), "terms": list(TERMS),
            "epistemic": list(EPISTEMIC), "pragmatic_gain": list(PRAGMATIC_GAIN),
            "pragmatic_cost": list(PRAGMATIC_COST), "fe_kinds": list(FE_KINDS), "units": UNITS,
            "truth": {"wind": [_r(v, 2) for v in sc.wind_steady],
                      "wind_speed": _r(np.hypot(*sc.wind_steady), 2),
                      "heading_bias_deg": _r(math.degrees(sc.heading_bias), 3),
                      "targets": np.round(sc.target_positions, 1).tolist(),
                      "n_targets": len(sc.target_positions),
                      "n_detected": len(out["true_targets_detected"])},
            "provenance": provenance}


def _score_stream(out):
    m = out["m"]
    return {"t": out["t"].tolist(),
            "err": np.hypot(out["x"] - m[:, 0], out["y"] - m[:, 1]).tolist()}


def _belief(out):
    m, P = out["m"], out["P"]
    xx, xy, yy = P[:, 0, 0], P[:, 0, 1], P[:, 1, 1]
    mid, rad = (xx + yy) / 2, np.hypot((xx - yy) / 2, xy)
    w, wP = out["wind_hat"], out["wind_P"]
    speed = np.hypot(w[:, 0], w[:, 1])
    s = np.maximum(speed, 1e-9)
    along = np.column_stack([w[:, 0] / s, w[:, 1] / s])
    across = np.column_stack([-along[:, 1], along[:, 0]])

    def sd(u):
        return np.sqrt(np.maximum(np.einsum("ti,tij,tj->t", u, wP, u), 0.0))
    return {"t": out["t"], "x": m[:, 0], "y": m[:, 1], "xx": xx, "xy": xy, "yy": yy,
            "sigma": np.maximum(xx * yy - xy ** 2, 0.0) ** 0.25,
            "major": np.sqrt(CHI2_95 * (mid + rad)),
            "minor": np.sqrt(CHI2_95 * np.maximum(mid - rad, 0.0)),
            "tilt": 0.5 * np.arctan2(2 * xy, xx - yy), "wx": w[:, 0], "wy": w[:, 1],
            "wspeed": speed, "wdir": np.arctan2(w[:, 1], w[:, 0]),
            # one-sigma half-width of the direction wedge; a wind that may well
            # be zero has no direction, so it opens to the half circle
            "wdir_sd": np.minimum(np.arctan2(sd(across), s), math.pi / 2),
            "wspeed_sd": sd(along), "bias_deg": np.degrees(m[:, 4]),
            "bias_sd_deg": np.degrees(np.sqrt(P[:, 4, 4]))}


def _plan(d, mode, i, G, q):
    T = d["terms"][mode]
    return {"plan": [int(a) for a in d["plans"][i]], "G": _r(G[i], 4), "q": _r(q[i], 6),
            "lnE": _r(d["lnE"][i], 3), "terms": {k: _r(T[k][i], 4) for k in TERMS}}


def _threat_at_mean(d, mode, cfg):
    """G of the same decision with threat exposure taken at the mean position,
    still at the flying agent's own price: each agent prices threats at its own
    stake (sec. 11 be), so CE's exposure is converted from CE's price."""
    T = d["terms"]
    own, ce = (hazard_price(cfg, "threat_per_min", d["rates"][k]["stake"]) for k in (mode, "ce"))
    return d["G"] - T[mode]["c_threat"] + T["ce"]["c_threat"] * (own / ce)


def _decision(d, out):
    """One record. The three agents' picks come from the one evaluation the
    planner made at this belief (`terms` holds every agent's scoring), under
    the flying agent's habit prior."""
    ag = out["agent"]
    gamma, mode, a = ag.cfg.mission.gamma, out["mode"], int(d["action"])
    P = d["P"]
    chosen = next(i for i, p in enumerate(d["plans"]) if tuple(p) == tuple(d["plan"]))
    order = np.argsort(d["G"])[:len(d["top"])]
    picks = {}
    for k in MODES:
        G = G_of(d["terms"], k)
        q, marg = select(d["plans"], G, gamma, d["lnE"])
        pick = int(d["picks"][k])
        best = max((i for i, p in enumerate(d["plans"]) if p[0] == pick), key=lambda i: q[i])
        picks[k] = {"action": pick, "p": _r(marg[pick], 6), **_plan(d, k, best, G, q)}
    _, marg = select(d["plans"], _threat_at_mean(d, mode, ag.cfg), gamma, d["lnE"])
    return {"t": _r(d["t"], 2), "x": _r(d["x"], 1), "y": _r(d["y"], 1), "psi": _r(d["psi"], 3),
            "m": [_r(v, 6) for v in d["m"]],
            "P": [float(f"{v:.6g}") for v in P[np.triu_indices(8)]],
            "sigma": _r(np.linalg.det(P[:2, :2]) ** 0.25, 2),
            "in_jam": ag.ctx.jammed_at(d["x"], d["y"]) >= 0,
            "action": a, "p": _r(d["marginals"][mode][a], 6),
            "marginal": [_r(v, 6) for v in d["marginals"][mode]],
            "chosen": _plan(d, mode, chosen, d["G"], d["q"]),
            "top": [_plan(d, mode, i, d["G"], d["q"]) for i in order],
            "picks": picks, "pick_threat_at_mean": int(np.argmax(marg)),
            "n_plans": len(d["plans"]),
            "n_looks": sum(1 for v in out["looks"] if v["t"] < d["t"] + 1e-9)}


def _looks(out):
    """Sparse search map: the prior in meta, then only cells a look moved."""
    shown = np.round(np.asarray(out["scenario"].intel_prior), 4)
    rows = []
    for v in out["looks"]:
        cells = []
        for c in v["cells"]:
            (x, y), p = c["cell"], round(c["post"], 4)
            if p != shown[y, x]:
                shown[y, x] = p
                cells.append([int(x), int(y), p])
        rows.append({"t": _r(v["t"], 2), "detect": bool(v["detect"]), "cells": cells})
    return rows


def map_after(run, n_looks):
    """The cell probabilities after the first n_looks looks (reader side)."""
    p = np.array(run["meta"]["prior"])
    for v in run["mission"]["looks"][:n_looks]:
        for x, y, q in v["cells"]:
            p[y, x] = q
    return p


def _free_energy(out):
    rows = [(f["t"], FE_KINDS.index(f["kind"]), f["F"], f["complexity"], f["accuracy"],
             f["surprise"]) for f in out["agent"].ekf.log]
    rows += [(v["t"], FE_KINDS.index("camera"), v["F"], v["complexity"], v["accuracy"],
              v["surprise"]) for v in out["looks"]]
    rows.sort(key=lambda r: r[0])                          # stable: order within a tick kept
    return {k: [r[i] for r in rows] for i, k in enumerate(FE_Q)}


# ------------------------------------------------------------- validation
def _truth(run):
    kind = run["meta"].get("kind")
    return kind if kind in ("encounter", "approach") else "truth"


def _columnar(run):
    return {_truth(run): run["truth"], "score": run["score"], "belief": run["mission"]["belief"],
            "free_energy": run["free_energy"],
            **({"reflex": run["reflex"]["log"]} if run["reflex"]["built"] else {})}


def validate(doc):
    """Raise ReplayError unless doc is a decoded schema 1.0 scene."""
    if not isinstance(doc, dict) or doc.get("schema") != SCHEMA:
        got = doc.get("schema") if isinstance(doc, dict) else type(doc).__name__
        raise ReplayError(f"schema {got!r}, this reader needs {SCHEMA!r}")
    if not doc.get("runs"):
        raise ReplayError("no runs")
    for name, run in doc["runs"].items():
        for s in ("meta",) + STREAMS:
            if s not in run:
                raise ReplayError(f"{name}: stream {s!r} missing")
        for s, cols in _columnar(run).items():
            if set(cols) != set(COLUMNS[s]):
                raise ReplayError(f"{name}.{s}: columns {sorted(set(cols) ^ set(COLUMNS[s]))}")
            if len({len(v) for v in cols.values()}) != 1:
                raise ReplayError(f"{name}.{s}: columns differ in length")
            if any(b < a for a, b in zip(cols["t"], cols["t"][1:])):
                raise ReplayError(f"{name}.{s}: time runs backwards")
        for s in ("decisions", "looks"):
            t = [d["t"] for d in run["mission"][s]]
            if t != sorted(t):
                raise ReplayError(f"{name}.mission.{s}: time runs backwards")
        for s in ("tactical", "reflex"):
            lv = run[s]
            if not lv["built"] and any(v for v in lv.values() if isinstance(v, list)):
                raise ReplayError(f"{name}.{s}: marked not built but holds data")
        if run["tactical"]["built"]:
            from interface import replay_traffic
            replay_traffic.validate(name, run)
        if run["reflex"]["built"]:
            from interface import replay_reflex
            replay_reflex.validate(name, run)
    return doc


# ------------------------------------------------------------- file format
def _map_columns(run, fn):
    r = dict(run, truth=fn(_truth(run), run["truth"]), score=fn("score", run["score"]),
             free_energy=fn("free_energy", run["free_energy"]))
    r["mission"] = dict(run["mission"], belief=fn("belief", run["mission"]["belief"]))
    if run.get("reflex", {}).get("built"):         # a missing stream is for validate to refuse
        r["reflex"] = dict(run["reflex"], log=fn("reflex", run["reflex"]["log"]))
    return r


def dumps(doc):
    validate(doc)
    enc = {k: _map_columns(r, lambda s, c: {n: encode(c[n], q) for n, q in COLUMNS[s].items()})
           for k, r in doc["runs"].items()}
    return json.dumps({**doc, "runs": enc}, separators=(",", ":"), allow_nan=False)


def loads(text):
    doc = json.loads(text)
    if not isinstance(doc, dict) or doc.get("schema") != SCHEMA:
        validate(doc)
    doc["runs"] = {k: _map_columns(r, lambda s, c: {n: decode(v) for n, v in c.items()})
                   for k, r in doc["runs"].items()}
    return validate(doc)


def write(path, doc):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    text = dumps(doc)
    with open(path, "w", encoding="utf8") as fh:
        fh.write(text + "\n")
    return len(text)


def read(path):
    with open(path, encoding="utf8") as fh:
        return loads(fh.read())


def at(t_col, t):
    """Index of the last sample at or before t: the frame the page shows."""
    return max(int(np.searchsorted(np.asarray(t_col), t + 1e-6, side="right")) - 1, 0)
