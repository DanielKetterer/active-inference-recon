"""N9: the page's sixth scene, "The early dodge", as written in documentation/
hypotheses.md ("N9 scene 6") before it was recorded.

It is the wind-shear half of the spec's "inferred dodge" fixture (spec test 2),
flown again with a recorder by the full agent and the detection-only one. As in
n6_scenes, `find` picks a moment's frame and `holds` checks it, written separately.

    python -m experiments.n9_record            # writes web/replays/scene6.json
    python -m experiments.n9_record describe   # recomputes its scene block only

It refuses to overwrite a recording, to record from uncommitted code, and to write
a flight that differs from the one flown without the recorder.
"""

import json
import os
import sys

from config import Config
from experiments import n9_compare as C
from experiments.n6_scenes import DEST, _git, provenance
from interface import replay as R
from interface.replay_reflex import ReflexRecorder
from sim.approach import fly_approach

SCENE, SEED, AGENTS = "scene6", 0, ("full", "detect")
FIXTURE = dict(strength=20.0, radius=1000.0, core=3000.0)
MOMENTS = ("escapes", "margin_gone", "reacts")
MAIN = "escapes"
PREDICTED = True


def fly_one(agent, cfg=None, seed=SEED, recorder=True):
    cfg = cfg or Config()
    rec = ReflexRecorder(cfg) if recorder else None
    return fly_approach(seed, agent, cfg, recorder=rec, **FIXTURE), rec


# ------------------------------------------------------------------- frames
def find(moment, runs):
    """(run the moment belongs to, time or None)."""
    who = "full" if moment == "escapes" else "detect"
    run = runs[who]
    if moment == "margin_gone":
        tr, margin = run["truth"], run["reflex"]["meta"]["stall_margin"]
        return who, next((t for t, v in zip(tr["t"], tr["ratio"]) if v < margin), None)
    if moment in ("escapes", "reacts"):
        log = run["reflex"]["log"]
        return who, next((t for t, on in zip(log["t"], log["flying"]) if on), None)
    raise KeyError(moment)


def holds(moment, runs, t):
    """Is the frame at t the one the text describes? From the wording."""
    full, detect = runs["full"], runs["detect"]
    if moment == "escapes":                  # flying it now, not just before, on the belief alone
        log, m = full["reflex"]["log"], full["reflex"]["meta"]
        i = R.at(log["t"], t)
        return log["flying"][i] and not any(log["flying"][:i]) and log["p_hazard"][i] >= m["engage"] - 1e-3 \
            and not any(log["detected"][:i + 1]) and log["loss"][i] < m["loss_limit"]
    if moment == "margin_gone":              # under the margin, never before, and nothing done about it yet
        tr, log, m = detect["truth"], detect["reflex"]["log"], detect["reflex"]["meta"]
        i, k = R.at(tr["t"], t), R.at(log["t"], t)
        return tr["ratio"][i] < m["stall_margin"] <= min(tr["ratio"][:i]) and not any(log["flying"][:k + 1])
    if moment == "reacts":                   # the same escape, set off by the measurement
        log = detect["reflex"]["log"]
        i = R.at(log["t"], t)
        return log["flying"][i] and not any(log["flying"][:i]) and log["detected"][i]
    raise KeyError(moment)


# --------------------------------------------------------------- description
def describe(runs):
    moments = []
    for m in MOMENTS:
        run, t = find(m, runs)
        moments.append({"id": m, "run": run, "happened": t is not None, "t": t})
    at = {m["id"]: m["t"] for m in moments}
    first = {k: r["reflex"]["maneuver"][0] if r["reflex"]["maneuver"] else None for k, r in runs.items()}
    # how often: the scored approaches with a cell (H9.3), not this one
    S = [r["out"] for r in C.rows() if r["job"][0] == "shear" and r["job"][2]]
    rep = {"lost_margin": {k: r["meta"]["truth"]["lost_margin"] for k, r in runs.items()},
           "lowest": {k: r["meta"]["truth"]["lowest"] for k, r in runs.items()},
           "cause": {k: e and e["cause"] for k, e in first.items()},
           "activations": {k: len(r["reflex"]["maneuver"]) for k, r in runs.items()},
           "p_at_escape": None if at["escapes"] is None else
           runs["full"]["reflex"]["log"]["p_hazard"][R.at(runs["full"]["reflex"]["log"]["t"], at["escapes"])],
           "seconds_sooner": None if None in (at["escapes"], at["reacts"]) else round(at["reacts"] - at["escapes"], 2),
           "seconds_late": None if None in (at["margin_gone"], at["reacts"]) else round(at["reacts"] - at["margin_gone"], 2),
           "scored": {"n": len(S), "lost": {a: sum(o[a]["lost_at_all"] for o in S) for a in ("full", "detect", "none")}}}
    main = next(m for m in moments if m["id"] == MAIN)
    event = bool(main["happened"] and holds(MAIN, runs, main["t"]) and not rep["lost_margin"]["full"]
                 and rep["lost_margin"]["detect"])
    if not main["happened"]:                                # fallback: the last frame
        main["t"] = runs["full"]["truth"]["t"][-1]
    return {"id": SCENE, "number": 6, "fixture": "inferred_dodge_shear", "seed": SEED, "main": MAIN,
            "predicted": PREDICTED, "event": event, "moments": moments, "report": rep}


def assemble(runs):
    doc = R.loads(R.dumps({"schema": R.SCHEMA, "scene": {}, "runs": runs}))
    doc["scene"] = describe(doc["runs"])
    return doc


def main(what="record"):
    dest = os.path.join(DEST, SCENE + ".json")
    if what == "describe":                                  # the flights stay as recorded
        doc = R.read(dest)
        doc["scene"] = describe(doc["runs"])
        R.write(dest, doc)
        return
    if os.path.exists(dest):
        sys.exit(f"{dest} exists: a scene is recorded once")
    dirty = _git("status", "--porcelain", "--", "python")
    if dirty:
        sys.exit("uncommitted changes under python/: commit first, so the recording names its code\n" + dirty)
    prov = dict(provenance(), planner="reflex.controller (the reflex N9 measures)")
    runs = {}
    for agent in AGENTS:
        (out, rec), (plain, _) = fly_one(agent), fly_one(agent, recorder=False)
        if out != plain:
            sys.exit(f"{agent}: recording changed the flight")
        runs[agent] = rec.run(out, "inferred_dodge_shear", prov)
    doc = assemble(runs)
    print(R.write(dest, doc), "bytes")
    print(json.dumps(doc["scene"], indent=1))


if __name__ == "__main__":
    main(*sys.argv[1:])
