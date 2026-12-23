"""N5: the H5.5 comparison on generated maps (documentation/hypotheses.md).
Agents full, goal-only, certainty-equivalent and lawnmower fly the same
generated scenarios (seeds 0 to 19, wind as drawn) to landing; decisions
are sampled from the action marginal.

Run:  python -m experiments.n5_grid [n_seeds] [n_procs]
Writes documentation/results/n5_grid.jsonl (resumable, one line per run)."""

import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import release1_config
from mission.lawnmower import LawnmowerAgent
from sim.mission import fly_mission
from world.scenario import generate

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results",
                   os.environ.get("N5_GRID_OUT", "n5_grid_h58.jsonl"))
# earlier runs: H5.5 n5_grid.jsonl, H5.7 n5_grid_h57.jsonl
AGENTS = ("lawnmower", "full", "goal_only", "ce")


def run_case(args):
    agent_name, seed = args
    cfg = release1_config()
    sc = generate(seed, cfg)
    t0 = time.time()
    if agent_name == "lawnmower":
        out = fly_mission(sc, cfg=cfg, seed=seed, agent=LawnmowerAgent(sc.known(), cfg),
                          max_time=10 * 3600)
    else:
        out = fly_mission(sc, mode=agent_name, seed=seed, cfg=cfg, decide="sample",
                          max_time=10 * 3600)
    m = out["m"]
    sweeps = []
    if agent_name != "lawnmower":
        from mission.guidance import SWEEP, MapCtx
        ctx = MapCtx(sc.known(), cfg)
        sweeps = [list(ctx.cell_of(d["x"], d["y"])) for d in out["decisions"]
                  if d["action"] == SWEEP]
    fuel_used = float(out["fuel_end"])
    hits = out["true_targets_detected"]
    return {"agent": agent_name, "seed": seed, "outcome": out["outcome"],
            "t_end": out["t_end"], "wall": time.time() - t0,
            "n_targets": out["n_targets"], "targets_detected": len(hits), "hits": hits,
            "per_100kg": 100.0 * len(hits) / max(fuel_used, 1e-9),
            "fuel_used": fuel_used, "fuel_left": float(sc.fuel_budget - fuel_used),
            "reserve": float(cfg.mission.fuel_reserve * sc.fuel_budget),
            "threat_dwell": float(out["threat_dwell"]),
            "pos_error_end": float(math.hypot(out["x"][-1] - m[-1][0], out["y"][-1] - m[-1][1])),
            "n_decisions": len(out["decisions"]), "sweeps": sweeps,
            "wind": float(np.hypot(*sc.wind_steady))}


def score(recs):
    by = {a: {r["seed"]: r for r in recs if r["agent"] == a} for a in AGENTS}
    L = []
    for a in AGENTS:
        rs = list(by[a].values())
        if rs:
            L.append(f"{a:9s} n={len(rs)} targets {sum(r['targets_detected'] for r in rs)}/"
                     f"{sum(r['n_targets'] for r in rs)}, per 100 kg "
                     f"{np.mean([r['per_100kg'] for r in rs]):.2f}, threat dwell total "
                     f"{sum(r['threat_dwell'] for r in rs):.0f} s (> 0 in "
                     f"{sum(r['threat_dwell'] > 0 for r in rs)}), returned "
                     f"{sum(r['outcome'] == 'returned' for r in rs)}, landing error median "
                     f"{np.median([r['pos_error_end'] for r in rs]):.0f} m")

    def paired(a, b, key="targets_detected"):
        s = sorted(set(by[a]) & set(by[b]))
        return s, [by[a][x][key] - by[b][x][key] for x in s]

    s, d = paired("full", "goal_only")
    if s:
        L.append(f"H5.5a full >= goal-only in {sum(v >= 0 for v in d)}/{len(s)} (>= 12/20); "
                 f"strictly more in {sum(v > 0 for v in d)}, fewer in {sum(v < 0 for v in d)}")
    if by["ce"] and by["full"]:
        c, f = by["ce"].values(), by["full"].values()
        L.append(f"H5.5b CE dwell total {sum(r['threat_dwell'] for r in c):.0f} s vs full "
                 f"{sum(r['threat_dwell'] for r in f):.0f} s; > 0 in "
                 f"{sum(r['threat_dwell'] > 0 for r in c)} vs {sum(r['threat_dwell'] > 0 for r in f)}")
    for a in ("full", "goal_only", "ce"):
        s, d = paired(a, "lawnmower")
        if s:
            L.append(f"H5.5c {a} > lawnmower in {sum(v > 0 for v in d)}/{len(s)} (>= 14/20)")
    sw = [r for r in by["full"].values() if r.get("sweeps")]
    if sw:
        tot = sum(len(r["sweeps"]) for r in sw)
        dist = sum(len({tuple(c) for c in r["sweeps"]}) for r in sw)
        L.append(f"repeat sweeps (full): {tot - dist}/{tot} = {(tot - dist) / max(tot, 1):.0%} "
                 f"(<= 20%)")
    return L


def main(n_seeds=20, procs=2):
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    done, recs = set(), []
    if os.path.exists(OUT):
        for line in open(OUT):
            r = json.loads(line)
            recs.append(r)
            done.add((r["agent"], r["seed"]))
    jobs = [(a, s) for s in range(n_seeds) for a in AGENTS if (a, s) not in done]
    with Pool(procs) as pool:
        for r in pool.imap_unordered(run_case, jobs):
            recs.append(r)
            with open(OUT, "a") as fh:
                fh.write(json.dumps(r) + "\n")
            print(f"{r['agent']} seed {r['seed']}: {r['outcome']} at {r['t_end'] / 3600:.2f} h, "
                  f"{r['targets_detected']}/{r['n_targets']} targets, {r['wall']:.0f} s wall",
                  flush=True)
    for line in score(recs):
        print(line)


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 20,
         int(sys.argv[2]) if len(sys.argv) > 2 else 2)
