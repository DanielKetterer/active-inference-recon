"""N8: the page's "keep it in view" scene, as written in documentation/
hypotheses.md ("N8 scene 5") before it was recorded.

It is the scored fixture (experiments/n8_scene.py), its first seed, flown again
with a recorder by the full agent and the rule-based one. As in n6_scenes,
`find` picks a moment's frame and `holds` checks it, written separately.

    python -m experiments.n8_record            # writes web/replays/scene5.json
    python -m experiments.n8_record describe   # recomputes its scene block only

It refuses to overwrite a recording, to record from uncommitted code, and to
write a flight that differs from the scored one.
"""

import json
import os
import sys

from config import Config
from experiments import n8_scene as F
from experiments.n6_scenes import DEST, _git, provenance
from interface import replay as R
from interface.replay_traffic import RESOLVED, TrafficRecorder
from sim.encounter import fly
from tactical.agent import MODES
from tactical.planner import CONTINUE

SCENE, SEED, AGENTS = "scene5", 0, ("full", "rule")
MOMENTS = ("resolved", "turns_away", "loses_sight")
MAIN = "resolved"
PREDICTED = True


def scored():
    with open(F.OUT) as fh:
        return [json.loads(line) for line in fh]


def fly_one(mode, cfg=None, seed=SEED, recorder=True):
    cfg = cfg or Config()
    rec = TrafficRecorder(cfg, seed) if recorder else None
    out = fly(F.intruder(cfg), mode, cfg, seed, duration=F.DURATION, recorder=rec)
    return out, rec


# ------------------------------------------------------------------- frames
def find(moment, runs):
    """(run the moment belongs to, time or None)."""
    if moment == "resolved":
        tac = runs["full"]["tactical"]
        return "full", next((t for t, mu in zip(tac["t"], tac["intent"]) if mu and max(mu[0]) >= RESOLVED), None)
    if moment == "turns_away":
        return "rule", next((p["t"] for p in runs["rule"]["tactical"]["plans"] if p["action"] != CONTINUE), None)
    if moment == "loses_sight":
        tr = runs["rule"]["traffic"]
        return "rule", next((t for t, v in zip(tr["t"], tr["intruders"][0]["in_view"]) if not v), None)
    raise KeyError(moment)


def guess(run, t):
    """The name of the tracker's most probable intent at t."""
    tac = run["tactical"]
    mu = tac["intent"][R.at(tac["t"], t)]
    return None if not mu else tac["meta"]["intents"][max(range(4), key=lambda j: mu[0][j])]


def sure(run, t):
    """The tracker's highest intent probability at t (0 with no track)."""
    tac = run["tactical"]
    mu = tac["intent"][R.at(tac["t"], t)]
    return max((max(m) for m in mu), default=0.0)


def holds(moment, runs, t):
    """Is the frame at t the one the text describes? From the wording."""
    full, rule = runs["full"], runs["rule"]
    if moment == "resolved":                 # sure now, never before, and it was in view all along
        tr = full["traffic"]
        before = [u for u in full["tactical"]["t"] if u < t - 1e-6]
        return sure(full, t) >= RESOLVED and all(sure(full, u) < RESOLVED for u in before) \
            and all(tr["intruders"][0]["in_view"][:R.at(tr["t"], t) + 1])
    if moment == "turns_away":               # the first turn, to the side away from the intruder
        P = rule["tactical"]["plans"]
        i = R.at([p["t"] for p in P], t)
        names = rule["tactical"]["meta"]["names"]
        tr, a = rule["traffic"], rule["traffic"]["intruders"][0]
        k = R.at(tr["t"], t)
        left_side = a["y"][k] > rule["truth"]["y"][k]              # it flies east here, so left is north
        return abs(P[i]["t"] - t) < 0.06 and names[P[i]["action"]] == ("right" if left_side else "left") \
            and all(names[p["action"]] == "continue" for p in P[:i])
    if moment == "loses_sight":              # out of view now, in view until now, and still unsure
        tr = rule["traffic"]
        i, v = R.at(tr["t"], t), tr["intruders"][0]["in_view"]
        return not v[i] and all(v[:i]) and sure(rule, t) < RESOLVED
    raise KeyError(moment)


# --------------------------------------------------------------- description
def describe(runs):
    moments = []
    for m in MOMENTS:
        run, t = find(m, runs)
        moments.append({"id": m, "run": run, "happened": t is not None, "t": t})
    S = scored()
    held = {m: sum(r["held"] for r in S if r["mode"] == m) for m in MODES}
    t5 = {m["id"]: m["t"] for m in moments}
    rep = {"seeds": len({r["seed"] for r in S}), "held": held,
           "resolved_at": RESOLVED,
           "rule_sure_at_loss": None if t5["loses_sight"] is None else sure(runs["rule"], t5["loses_sight"]),
           "rule_blind": sum(not v for v in runs["rule"]["traffic"]["intruders"][0]["in_view"]) / R.TRUTH_HZ,
           "full_blind": sum(not v for v in runs["full"]["traffic"]["intruders"][0]["in_view"]) / R.TRUTH_HZ,
           "nearest": {k: min(r["traffic"]["intruders"][0]["distance"]) for k, r in runs.items()},
           "full_sure_of": None if t5["resolved"] is None else guess(runs["full"], t5["resolved"]),
           "rule_guess_at_loss": None if t5["loses_sight"] is None else guess(runs["rule"], t5["loses_sight"]),
           "true_intent": runs["full"]["tactical"]["meta"]["intents"][
               runs["full"]["traffic"]["intruders"][0]["intent"][0]],
           "lost_separation": {k: r["meta"]["truth"]["lost_separation"] for k, r in runs.items()},
           "information_flips": sum(p["picks"]["full"]["action"] != p["picks"]["no_info"]["action"]
                                    for p in runs["full"]["tactical"]["plans"]),
           "decisions": len(runs["full"]["tactical"]["plans"])}
    tr = runs["full"]["traffic"]
    blind = [t for t, seen in zip(tr["t"], tr["intruders"][0]["in_view"]) if not seen]
    sure_at = t5["resolved"] if t5["resolved"] is not None else float("inf")
    rep["full_blind_before_sure"] = sum(t <= sure_at for t in blind) / R.TRUTH_HZ
    rep["full_blind_only_after"] = bool(blind) and min(blind) > sure_at
    rep["rule_gave_more_room"] = rep["nearest"]["rule"] > rep["nearest"]["full"]
    main = next(m for m in moments if m["id"] == MAIN)
    event = bool(main["happened"] and holds(MAIN, runs, main["t"]) and t5["loses_sight"] is not None)
    if not main["happened"]:                                # fallback: the last frame
        main["t"] = runs["full"]["tactical"]["t"][-1]
    return {"id": SCENE, "number": 5, "fixture": "keep_it_in_view", "seed": SEED, "main": MAIN,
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
    prov = dict(provenance(), planner="tactical.planner (the planner N8 measures)")
    runs = {}
    for mode in AGENTS:
        out, rec = fly_one(mode)
        was = next(r for r in scored() if r["mode"] == mode and r["seed"] == SEED)
        for k in ("lost", "closest", "deviation", "extra_fuel"):
            if out[k] != was[k]:
                sys.exit(f"{mode}: {k} is {out[k]}, the scored flight had {was[k]}")
        runs[mode] = rec.run(out, "keep_it_in_view", prov)
    doc = assemble(runs)
    print(R.write(dest, doc), "bytes")
    print(json.dumps(doc["scene"], indent=1))


if __name__ == "__main__":
    main(*sys.argv[1:])
