"""N5: H5.4, headwind_fuel_graded (documentation/hypotheses.md). Full
missions to landing; decisions sampled from the action marginal.

Run:  python -m experiments.n5_headwind [n_seeds] [n_procs]
Writes documentation/results/n5_headwind.jsonl (resumable)."""

import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import release1_config
from mission.guidance import RETURN
from sim.mission import fly_mission
from world.scenario import fixture

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results", "n5_headwind.jsonl")
CASES = ("hw_full", "hw_ce")


def run_case(args):
    case, seed = args
    cfg = release1_config()
    mode = case.split("_")[1]
    sc = fixture("headwind_fuel_graded", cfg)
    t0 = time.time()
    out = fly_mission(sc, mode=mode, seed=seed, cfg=cfg, decide="sample", max_time=10 * 3600)
    decs = out["decisions"]
    ret = next((d for d in decs if d["action"] == RETURN), None)
    last = ret if ret is not None else decs[-1]
    reserve = cfg.mission.fuel_reserve * sc.fuel_budget
    return {"case": case, "seed": seed, "mode": mode, "outcome": out["outcome"],
            "t_end": out["t_end"], "wall": time.time() - t0,
            "fuel_left": float(sc.fuel_budget - out["fuel_end"]), "reserve": float(reserve),
            "above_reserve": bool(sc.fuel_budget - out["fuel_end"] >= reserve),
            "t_return": float(ret["t"]) if ret is not None else None,
            "shadow_launch": float(decs[0]["rates"][mode]["shadow"]),
            "shadow_at_return": float(last["rates"][mode]["shadow"]),
            "shadow_series": [[d["t"], d["rates"][mode]["shadow"], d["rates"][mode]["stake"]]
                              for d in decs],
            "threat_dwell": float(out["threat_dwell"]),
            "n_decisions": len(decs),
            "mean_decision_s": float(np.mean([d["time"] for d in decs]))}


def score(recs):
    L = []
    for c in CASES:
        rs = [r for r in recs if r["case"] == c]
        if not rs:
            continue
        ratio = [r["shadow_at_return"] / r["shadow_launch"] for r in rs if r["shadow_launch"] > 0]
        L.append(f"{c}: n={len(rs)} returned {sum(r['outcome'] == 'returned' for r in rs)}, above "
                 f"reserve {sum(r['above_reserve'] for r in rs)}/{len(rs)} (10/10), shadow at "
                 f"Return / launch >= 1.5 in {sum(x >= 1.5 for x in ratio)}/{len(ratio)} "
                 f"(median {np.median(ratio):.2f}), Return at {np.median([r['t_return'] or np.nan for r in rs]) / 3600:.1f} h median")
    return L


def main(n_seeds=10, procs=2):
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    done, recs = set(), []
    if os.path.exists(OUT):
        for line in open(OUT):
            r = json.loads(line)
            recs.append(r)
            done.add((r["case"], r["seed"]))
    jobs = [(c, s) for s in range(n_seeds) for c in CASES if (c, s) not in done]
    with Pool(procs) as pool:
        for r in pool.imap_unordered(run_case, jobs):
            recs.append(r)
            with open(OUT, "a") as fh:
                fh.write(json.dumps(r) + "\n")
            print(f"{r['case']} seed {r['seed']}: {r['outcome']} at {r['t_end'] / 3600:.2f} h, "
                  f"{r['wall']:.0f} s wall", flush=True)
    for line in score(recs):
        print(line)


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 10,
         int(sys.argv[2]) if len(sys.argv) > 2 else 2)
