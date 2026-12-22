"""N6: the page's scenes, as pre-registered in documentation/hypotheses.md
("N6 scenes", written and committed before any of these runs).

Each scene is one fixture, one seed and two agents (full and ce), flown once
on the N5 mission planner. A scene's button lands on a frame defined by a
predicate on the replay. For every moment there are two pieces of code:
`find` (which frame) and `holds` (is this frame what the text says), written
separately so that one checks the other. If the scene's event does not
happen, `event` is false, the button lands on the stated fallback frame, and
the page says so. The scenario is not tuned (spec instruction 8).

    python -m experiments.n6_scenes            # record what is missing
    python -m experiments.n6_scenes scene2     # one scene

Writes web/replays/<scene>.json. It refuses to overwrite a recording, and to
record from a tree with uncommitted changes to the simulation, so the commit
in the file is the code that flew.
"""

import math
import os
import platform
import subprocess
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import release1_config
from interface import replay as R
from mission.guidance import EXIT, LANDMARK, ORBIT, RETURN, SWEEP, TRANSIT
from sim.mission import fly_mission
from world.scenario import fixture

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
DEST = os.path.join(ROOT, "web", "replays")
AGENTS = ("full", "ce")
NORTH = (1, 2, 3)                      # Transit NE, N, NW
MOVES_OUT = TRANSIT + (EXIT,)          # scene 3: a sweep across the edge is not leaving
NEAR_CELLS = 5000.0                    # scene 1: "before 5 km north of base" (H5.6)
CALIBRATED = 5.0                       # m, position sigma
BLURRED = 250.0                        # m, half a 500 m search sub-cell

SCENES = {
    "scene1": dict(number=1, fixture="denied_launch_3", seed=0, decide="sample", max_time=3600.0,
                   predicted=True, main="step_out", moments=("step_out", "calibrated", "ce_commits")),
    "scene2": dict(number=2, fixture="landmark_detour", seed=0, decide="mode", max_time=3600.0,
                   predicted=True, main="landmark", moments=("landmark", "fix", "closest")),
    "scene3": dict(number=3, fixture="reacquire_gps", seed=0, decide="sample", max_time=5400.0,
                   predicted=False, main="leave", moments=("leave", "regained")),
    "scene4": dict(number=4, fixture="headwind_fuel_graded", seed=0, decide="sample",
                   max_time=36000.0, predicted=False, main="ce_lands",
                   moments=("ce_turns_home", "ce_lands")),
}


def stop_rule(scene, sc):
    if scene == "scene1":                                   # n5_denied's rule
        y0 = float(sc.base[1])
        return lambda t, s, agent: s.y > y0 + 15000.0
    if scene == "scene2":                                   # n4_scenes' rule for H4.5
        ty = float(sc.zones.threats[0].center[1])
        return lambda t, s, agent: agent.view()[1] > ty + 3000.0
    return None


# ------------------------------------------------------------ small readers
def decision_at(run, t):
    """The decision in force at t."""
    ds = run["mission"]["decisions"]
    i = R.at([d["t"] for d in ds], t)
    return i, ds[i]


def sample(run, stream, col, t):
    if t is None:
        return None
    cols = run["mission"]["belief"] if stream == "belief" else run[stream]
    return cols[col][R.at(cols["t"], t)]


def _first(seq):
    return next(iter(seq), None)


def _threat_edge(run):
    x, y, r = run["meta"]["threats"][0]
    return np.hypot(np.subtract(run["truth"]["x"], x), np.subtract(run["truth"]["y"], y)) - r


def _step_out(run):
    """First GPS sample, if it comes before 5 km north of base."""
    tr, y0 = run["truth"], run["meta"]["base"][1]
    for t, y, g in zip(tr["t"], tr["y"], tr["gps_up"]):
        if y > y0 + NEAR_CELLS:
            return None
        if g:
            return t


def _reaches_north(run):
    tr, y0 = run["truth"], run["meta"]["base"][1]
    return _first(t for t, y in zip(tr["t"], tr["y"]) if y > y0 + NEAR_CELLS)


def _landmark(run):
    ty, b = run["meta"]["threats"][0][1], run["mission"]["belief"]
    past = _first(t for t, y in zip(b["t"], b["y"]) if y > ty)
    return _first(d["t"] for d in run["mission"]["decisions"]
                  if d["action"] == LANDMARK and (past is None or d["t"] < past))


def _fix(run):
    t0, fe, b = _landmark(run), run["free_energy"], run["mission"]["belief"]
    if t0 is None:
        return None
    kind = R.FE_KINDS.index("landmark")
    tf = _first(t for t, k in zip(fe["t"], fe["kind"]) if k == kind and t > t0)
    before = decision_at(run, t0)[1]["sigma"]
    return None if tf is None else _first(
        t for t, s in zip(b["t"], b["sigma"]) if t >= tf and s < before)


def _leave(run):
    """(decision time, crossing time) of the first trip out of the zone into
    GPS after a sweep inside it: the decision in force at the crossing was
    made inside the zone, moves out (Transit or Exit), and the search goes
    on afterwards."""
    ds, tr = run["mission"]["decisions"], run["truth"]
    t0 = _first(d["t"] for d in ds if d["action"] == SWEEP and d["in_jam"])
    if t0 is None:
        return None
    up = tr["gps_up"]
    for i in range(1, len(up)):
        if up[i] and not up[i - 1] and tr["t"][i] > t0:
            d = decision_at(run, tr["t"][i])[1]
            if (d["in_jam"] and d["action"] in MOVES_OUT
                    and any(e["action"] == SWEEP and e["t"] > tr["t"][i] for e in ds)):
                return d["t"], tr["t"][i]
    return None


def short_of_fuel(run):
    """The spec's scene 4 event: landed under the reserve, or not at all."""
    return (run["meta"]["outcome"] != "returned"
            or run["truth"]["fuel_left"][-1] < run["meta"]["fuel_reserve"])


# ------------------------------------------------------------------- frames
def find(moment, runs):
    """(run the moment belongs to, time or None)."""
    full, ce = runs["full"], runs["ce"]
    if moment == "step_out":
        return "full", _step_out(full)
    if moment == "calibrated":
        t0 = _step_out(full)
        return "full", None if t0 is None else _first(
            d["t"] for d in full["mission"]["decisions"]
            if d["t"] > t0 and d["action"] in NORTH and d["sigma"] <= CALIBRATED)
    if moment == "ce_commits":
        return "ce", _reaches_north(ce)
    if moment == "landmark":
        return "full", _landmark(full)
    if moment == "fix":
        return "full", _fix(full)
    if moment == "closest":
        return "full", full["truth"]["t"][int(np.argmin(_threat_edge(full)))]
    if moment in ("leave", "regained"):
        r = _leave(full)
        return "full", None if r is None else r[moment == "regained"]
    if moment == "ce_turns_home":
        return "ce", _first(d["t"] for d in ce["mission"]["decisions"] if d["action"] == RETURN)
    if moment == "ce_lands":
        return "ce", ce["truth"]["t"][-1]
    raise KeyError(moment)


def fallback(scene, runs):
    """Where the scene's button lands when its event did not happen."""
    full = runs["full"]
    if scene == "scene1":                    # it commits north uncalibrated
        return "full", _reaches_north(full)
    if scene == "scene2":                    # nearest the threat
        return find("closest", runs)
    if scene == "scene3":                    # the widest belief while denied
        b, tr = full["mission"]["belief"], full["truth"]
        denied = [(s, -t) for t, s in zip(b["t"], b["sigma"])
                  if not tr["gps_up"][R.at(tr["t"], t)]]
        return "full", -max(denied)[1]
    raise KeyError(scene)                    # scene 4's frame always exists


def holds(moment, runs, t):
    """Is the frame at time t the one the text describes? Written from the
    pre-registered wording, not from `find`."""
    full, ce = runs["full"], runs["ce"]
    if moment == "step_out":
        tr = full["truth"]
        i, top = R.at(tr["t"], t), full["meta"]["base"][1] + NEAR_CELLS
        return (tr["gps_up"][i] and not any(tr["gps_up"][:i]) and max(tr["y"][:i + 1]) <= top)
    if moment == "calibrated":
        i, d = decision_at(full, t)
        ups = [full["truth"]["gps_up"][R.at(full["truth"]["t"], v["t"])]
               for v in full["mission"]["decisions"][:i + 1]]
        return (abs(d["t"] - t) < 0.26 and d["action"] in NORTH and d["sigma"] <= CALIBRATED
                and any(ups))
    if moment == "ce_commits":
        tr = ce["truth"]
        i, top = R.at(tr["t"], t), ce["meta"]["base"][1] + NEAR_CELLS
        return tr["y"][i] > top and all(y <= top for y in tr["y"][:i])
    if moment == "landmark":
        i, d = decision_at(full, t)
        ty = full["meta"]["threats"][0][1]
        return (abs(d["t"] - t) < 0.26 and d["action"] == LANDMARK and d["y"] <= ty
                and all(v["action"] != LANDMARK for v in full["mission"]["decisions"][:i]))
    if moment == "fix":
        fe, b, k = full["free_energy"], full["mission"]["belief"], R.FE_KINDS.index("landmark")
        ds = [d for d in full["mission"]["decisions"] if d["action"] == LANDMARK and d["t"] <= t]
        return bool(ds) and any(q == k and ds[0]["t"] < u <= t for u, q in zip(fe["t"], fe["kind"])) \
            and b["sigma"][R.at(b["t"], t)] < ds[0]["sigma"]
    if moment == "closest":
        return _threat_edge(full)[R.at(full["truth"]["t"], t)] == _threat_edge(full).min()
    if moment == "leave":
        i, d = decision_at(full, t)
        ds, tr = full["mission"]["decisions"], full["truth"]
        t1 = ds[i + 1]["t"] if i + 1 < len(ds) else math.inf
        seg = [g for u, g in zip(tr["t"], tr["gps_up"]) if d["t"] <= u <= t1 + 0.5]
        return (abs(d["t"] - t) < 0.26 and d["in_jam"] and d["action"] in MOVES_OUT
                and any(b and not a for a, b in zip(seg, seg[1:]))
                and any(v["action"] == SWEEP and v["in_jam"] for v in ds[:i])
                and any(v["action"] == SWEEP for v in ds[i + 1:]))
    if moment == "regained":
        tr = full["truth"]
        i = R.at(tr["t"], t)
        return (tr["gps_up"][i] and not tr["gps_up"][i - 1]
                and decision_at(full, t)[1]["action"] in MOVES_OUT
                and any(d["action"] == SWEEP and d["in_jam"] and d["t"] < t
                        for d in full["mission"]["decisions"]))
    if moment == "widest":                                  # scene 3's fallback
        b, tr = full["mission"]["belief"], full["truth"]
        i = R.at(b["t"], t)
        return (not tr["gps_up"][R.at(tr["t"], t)] and b["sigma"][i] == max(
            v for u, v in zip(b["t"], b["sigma"]) if not tr["gps_up"][R.at(tr["t"], u)]))
    if moment == "ce_turns_home":
        i, d = decision_at(ce, t)
        return abs(d["t"] - t) < 0.26 and d["action"] == RETURN and \
            all(v["action"] != RETURN for v in ce["mission"]["decisions"][:i])
    if moment == "ce_lands":
        return R.at(ce["truth"]["t"], t) == len(ce["truth"]["t"]) - 1
    raise KeyError(moment)


# --------------------------------------------------------- scene description
def describe(scene, runs):
    """The scene block of the replay: moments, and the numbers its text uses."""
    S = SCENES[scene]
    full, ce = runs["full"], runs["ce"]
    moments = []
    for m in S["moments"]:
        run, t = find(m, runs)
        moments.append({"id": m, "run": run, "happened": t is not None, "t": t})
    main = next(m for m in moments if m["id"] == S["main"])
    event = short_of_fuel(ce) if scene == "scene4" else main["happened"]
    if not main["happened"]:
        main["run"], main["t"] = fallback(scene, runs)
    rep = {}
    if scene == "scene1":
        t0 = _step_out(full)
        out = [d for d in full["mission"]["decisions"] if t0 is not None and d["t"] >= t0
               and full["truth"]["gps_up"][R.at(full["truth"]["t"], d["t"])]]
        rep = {"orbit_outside": any(d["action"] == ORBIT for d in out),
               "sweep_outside": any(d["action"] == SWEEP for d in out),
               "ce_stepped_out": _step_out(ce) is not None,
               "full_err_north": sample(full, "score", "err", _reaches_north(full)),
               "ce_err_north": sample(ce, "score", "err", _reaches_north(ce)),
               "full_t_north": _reaches_north(full), "ce_t_north": _reaches_north(ce),
               "full_fuel_north": sample(full, "truth", "fuel_left", _reaches_north(full)),
               "ce_fuel_north": sample(ce, "truth", "fuel_left", _reaches_north(ce))}
    elif scene == "scene2":
        edge = {k: round(float(_threat_edge(r).min()), 1) for k, r in runs.items()}
        t0, tf = _landmark(full), _fix(full)
        d = None if t0 is None else decision_at(full, t0)[1]
        rep = {"min_edge": edge, "dwell": {k: r["truth"]["dwell"][-1] for k, r in runs.items()},
               "covariance_driven": None if d is None else d["pick_threat_at_mean"] != LANDMARK,
               "sigma_before": None if d is None else d["sigma"],
               "sigma_after": sample(full, "belief", "sigma", tf),
               "ce_landmark": _landmark(ce) is not None}
    elif scene == "scene3":
        r = _leave(full)
        b, tr = full["mission"]["belief"], full["truth"]
        den = [s for t, s in zip(b["t"], b["sigma"]) if not tr["gps_up"][R.at(tr["t"], t)]]
        rep = {"sigma_max_denied": max(den),
               "sigma_at_leave": None if r is None else decision_at(full, r[0])[1]["sigma"],
               "by_exit": r is not None and decision_at(full, r[0])[1]["action"] == EXIT,
               "goal_only_agrees": None if r is None else (
                   decision_at(full, r[0])[1]["picks"]["goal_only"]["action"]
                   == decision_at(full, r[0])[1]["action"]),
               "blur_line": BLURRED,
               "blurred": r is not None and decision_at(full, r[0])[1]["sigma"] >= BLURRED,
               "ce_left": _leave(ce) is not None,
               "ce_sigma_max_denied": max([s for t, s in zip(ce["mission"]["belief"]["t"],
                                                             ce["mission"]["belief"]["sigma"])
                                           if not ce["truth"]["gps_up"][R.at(ce["truth"]["t"], t)]]
                                          or [0.0]),
               "detected": {k: r_["meta"]["truth"]["n_detected"] for k, r_ in runs.items()}}
    else:
        th = {k: find_return(r) for k, r in runs.items()}
        rep = {"fuel_landing": {k: r["truth"]["fuel_left"][-1] for k, r in runs.items()},
               "margin": {k: round(r["truth"]["fuel_left"][-1] - r["meta"]["fuel_reserve"], 2)
                          for k, r in runs.items()},
               "short": {k: short_of_fuel(r) for k, r in runs.items()},
               "wind_est_at_return": {k: sample(runs[k], "belief", "wspeed", t)
                                      for k, t in th.items()},
               "t_return": th}
    return {"id": scene, "number": S["number"], "fixture": S["fixture"], "seed": S["seed"],
            "main": S["main"], "predicted": S["predicted"], "event": bool(event),
            "moments": moments, "report": rep}


def find_return(run):
    return _first(d["t"] for d in run["mission"]["decisions"] if d["action"] == RETURN)


# ---------------------------------------------------------------- recording
def _git(*a):
    return subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True).stdout.strip()


def provenance():
    from mission import guidance, rollout
    return {"commit": _git("rev-parse", "HEAD"), "python": platform.python_version(),
            "numpy": np.__version__, "machine": platform.machine(),
            "planner": "mission.planner (the planner N5 measures)"}


def fly(args):
    scene, mode = args
    S, cfg = SCENES[scene], release1_config()
    sc = fixture(S["fixture"], cfg)
    rec = R.Recorder(sc)
    t0 = time.time()
    out = fly_mission(sc, mode=mode, seed=S["seed"], cfg=cfg, decide=S["decide"],
                      max_time=S["max_time"], stop=stop_rule(scene, sc), recorder=rec)
    print(f"{scene} {mode}: {out['outcome']} at {out['t_end'] / 60:.1f} min, "
          f"{len(out['decisions'])} decisions, {time.time() - t0:.0f} s wall", flush=True)
    return scene, mode, rec.run(out, S["seed"], S["decide"], provenance())


def assemble(scene, runs):
    """Describe from the decoded file, so the text's numbers are the ones a
    reader of the file gets."""
    doc = R.loads(R.dumps({"schema": R.SCHEMA, "scene": {}, "runs": runs}))
    doc["scene"] = describe(scene, doc["runs"])
    return doc


def main(names, procs=2):
    dirty = _git("status", "--porcelain", "--", "python")
    if dirty:
        sys.exit("uncommitted changes under python/: commit first, so the recording names its code\n"
                 + dirty)
    names = [n for n in (names or SCENES) if not os.path.exists(os.path.join(DEST, n + ".json"))]
    runs = {n: {} for n in names}
    with Pool(procs) as pool:
        for scene, mode, run in pool.imap_unordered(fly, [(n, a) for n in names for a in AGENTS]):
            runs[scene][mode] = run
            if len(runs[scene]) == len(AGENTS):
                doc = assemble(scene, {a: runs[scene][a] for a in AGENTS})
                size = R.write(os.path.join(DEST, scene + ".json"), doc)
                s = doc["scene"]
                print(f"{scene}: event {s['event']} (predicted {s['predicted']}), {size / 1e6:.2f} MB\n"
                      f"  moments {s['moments']}\n  report {s['report']}", flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
