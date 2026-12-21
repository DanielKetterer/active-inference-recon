"""N5: the sweep results the page shows (H5.9, documentation/hypotheses.md).

Reads documentation/results/n5_sweep_h59.jsonl (sweeps A and B, 2,400
missions) and writes web/replays/n5_results.json. Every number the page's
results section shows is a field of that file, so web/check_replay.py can
compare each one with it, as it does for the replays.

    python -m experiments.n5_results

Statistics are the pre-registered ones: paired differences by seed, mean
with a percentile bootstrap 95% interval (n5_sweep.boot_ci, 10,000
resamples, seed 0). Verdicts: "supported" if the interval lies above 0 (the
predicted direction), "not supported" if it lies below 0 or the mean is not
in the predicted direction (an all-zero difference included), otherwise
"inconclusive".
"""

import hashlib
import json
import os

import numpy as np

from config import Config
from experiments.n5_sweep import AGENTS, OUT, boot_ci, cell_key, cells

DEST = os.path.join(os.path.dirname(__file__), "..", "..", "web", "replays", "n5_results.json")
HARDEST, EASIEST = cell_key(25000.0, 20.0, 0.5), cell_key(15000.0, 20.0, 0.0)
MED0, MED50 = cell_key(20000.0, 20.0, 0.0), cell_key(20000.0, 20.0, 0.5)
CALM, GALE = cell_key(20000.0, 0.0, 0.2), cell_key(20000.0, 25.0, 0.2)


def verdict(mean, lo, hi):
    if lo > 0:
        return "supported"
    if hi < 0 or mean <= 0:
        return "not supported"
    return "inconclusive"


def build(path=OUT):
    raw = open(path, "rb").read()
    recs = [json.loads(line) for line in raw.decode("utf8").splitlines() if line.strip()]
    by = {(r["cell"], r["agent"], r["seed"]): r for r in recs}
    seeds = sorted({r["seed"] for r in recs})
    keys = [cell_key(z, w, d) for _, z, w, d in cells()]
    assert len(by) == len(recs) == len(keys) * len(AGENTS) * len(seeds), "duplicates or gaps"

    def col(c, a, k):
        return np.array([float(by[c, a, s][k]) for s in seeds])

    def diff(c, a, b, k):
        return col(c, a, k) - col(c, b, k)

    def row(qid, d):
        m, lo, hi = boot_ci(d)
        return {"id": qid, "mean": round(m, 4), "lo": round(lo, 4), "hi": round(hi, 4),
                "verdict": verdict(m, lo, hi), "n": len(d)}

    hyp = [row("H5.9a", col(GALE, "ce", "failure") - col(CALM, "ce", "failure")),
           row("H5.9b", diff(HARDEST, "ce", "goal_only", "threat_dwell")),
           row("H5.9b-did", diff(MED50, "ce", "goal_only", "threat_dwell")
               - diff(MED0, "ce", "goal_only", "threat_dwell")),
           row("H5.9c", diff(HARDEST, "full", "goal_only", "targets_detected")),
           row("H5.9c-did", diff(HARDEST, "full", "goal_only", "targets_detected")
               - diff(EASIEST, "full", "goal_only", "targets_detected"))]
    agents = {}
    for a in AGENTS:
        rs = [r for r in recs if r["agent"] == a]
        dw = np.array([r["threat_dwell"] for r in rs])
        agents[a] = {"missions": len(rs),
                     "targets_mean": round(float(np.mean([r["targets_detected"] for r in rs])), 4),
                     "failures": int(sum(r["failure"] for r in rs)),
                     "dwell_p90": round(float(np.percentile(dw, 90)), 2),
                     "zone_share_median": round(float(np.median([r["zone_share"] for r in rs])), 4)}
    lawn = [r for r in recs if r["agent"] == "lawnmower" and r["failure"]]
    beats = [boot_ci(diff(c, p, "lawnmower", "targets_detected"))[1] > 0
             for c in keys for p in ("full",)]
    pooled = lambda a, b, k: np.concatenate([diff(c, a, b, k) for c in keys])
    fd = {b: row("full-" + b, pooled("full", b, "threat_dwell")) for b in ("ce", "goal_only")}
    ft = {b: row("full-" + b, pooled("full", b, "targets_detected")) for b in ("ce", "goal_only")}
    for d in (*fd.values(), *ft.values()):          # description, not hypotheses
        d.pop("verdict")
        d["excludes_zero"] = d["lo"] > 0 or d["hi"] < 0
    zone = [float(np.median(col(c, "full", "zone_share"))) for c in keys]
    planner = [r for r in recs if r["agent"] != "lawnmower"]
    wind_cells = {cell_key(z, w, d) for s, z, w, d in cells() if s == "A"}
    out = {"schema": "n5-1",
           "n_wind_cells": len(wind_cells),
           "planner_failures": int(sum(r["failure"] for r in planner)),
           "planner_failures_fuel": int(sum(r["outcome"] == "fuel_exhausted" for r in planner)),
           "planner_failures_wind_cells": int(sum(r["failure"] for r in planner
                                                  if r["cell"] in wind_cells)),
           "planner_dwell_max": round(max(r["threat_dwell"] for r in planner), 1),
           "source": {"file": "documentation/results/n5_sweep_h59.jsonl",
                      "sha256": hashlib.sha256(raw).hexdigest()},
           "n_missions": len(recs), "n_cells": len(keys), "n_seeds": len(seeds),
           "n_agents": len(AGENTS), "interval": 0.95, "n_boot": Config().sim.bootstrap, "dwell_limit": Config().mission.threat_dwell_limit,
           "agents": agents, "hypotheses": {h["id"][4:].replace("-", "_"): h for h in hyp},   # a, b, b_did, c, c_did
           "check_passed": all(z >= Config().sweep.min_zone_share for z in zone),
           "zone_share_min": round(min(zone), 4), "zone_share_max": round(max(zone), 4),
           "lawnmower": {"failures_by_dwell": sum(r["threat_dwell"] > Config().mission.threat_dwell_limit
                                                  for r in lawn),
                         "zone_share_median": agents["lawnmower"]["zone_share_median"]},
           "full_beats_lawnmower_cells": int(sum(beats)),
           "full_dwell": fd, "full_targets": ft}
    return out


def main():
    out = build()
    with open(DEST, "w", encoding="utf8") as fh:
        json.dump(out, fh, indent=1)
        fh.write("\n")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
