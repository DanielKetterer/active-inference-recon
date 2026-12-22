"""N5: H5.6, scene 1 as a new hypothesis (documentation/hypotheses.md).
Launch inside a jammed zone whose GPS edge is 1, 3, 5 or 8 km south; does
the agent step out to calibrate first, and up to what distance?

Run:  python -m experiments.n5_denied [n_seeds] [n_procs]
Writes documentation/results/n5_denied.jsonl (resumable)."""

import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import release1_config
from mission.guidance import NAMES
from sim.mission import fly_mission
from world.scenario import fixture, DENIED_LAUNCH

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results", "n5_denied.jsonl")
CASES = tuple(f"{f}:{a}" for f in DENIED_LAUNCH for a in ("full", "ce"))


def run_case(args):
    case, seed = args
    name, mode = case.split(":")
    cfg = release1_config()
    sc = fixture(name, cfg)
    z = sc.zones.jammed[0]
    edge = float(z.vertices[:, 1].min())
    y0 = float(sc.base[1])

    def stop(t, s, agent):
        return s.y > y0 + 15000.0

    t0 = time.time()
    out = fly_mission(sc, mode=mode, seed=seed, cfg=cfg, decide="sample", max_time=3600,
                      stop=stop)
    y = out["y"]
    north = np.flatnonzero(y > y0 + 5000.0)
    upto = north[0] if len(north) else len(y)
    stepped = bool((y[:upto] < edge).any())
    decs = out["decisions"]
    outside = [d for d in decs if d["y"] < edge]
    return {"case": case, "fixture": name, "d_km": float(name.split("_")[-1]), "mode": mode,
            "seed": seed, "outcome": out["outcome"], "t_end": out["t_end"],
            "wall": time.time() - t0, "stepped_out": stepped,
            "decisions_outside": len(outside),
            "min_sigma_outside": (float(min(np.linalg.det(d["P"][:2, :2]) ** 0.25
                                            for d in outside)) if outside else None),
            "actions": [NAMES[d["action"]] for d in decs[:10]]}


def score(recs):
    L = []
    for mode in ("full", "ce"):
        row = []
        for f in DENIED_LAUNCH:
            rs = [r for r in recs if r["fixture"] == f and r["mode"] == mode]
            if rs:
                row.append(f"{f.split('_')[-1]} km: {sum(r['stepped_out'] for r in rs)}/{len(rs)}")
        L.append(f"{mode}: stepped out before y0 + 5 km at " + ", ".join(row))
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
            print(f"{r['case']} seed {r['seed']}: stepped out {r['stepped_out']}, "
                  f"{r['wall']:.0f} s wall", flush=True)
    for line in score(recs):
        print(line)


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 10,
         int(sys.argv[2]) if len(sys.argv) > 2 else 2)
