"""N5: the pre-registered threat-drift protocol (documentation/hypotheses.md,
H5.1 to H5.3). Decisions are sampled from the action marginal, as N5 is
specified; a seed changes sensor noise, turbulence and the sampling.

Run:  python -m experiments.n5_scenes [n_seeds] [n_procs]
Writes documentation/results/n5_scenes.jsonl (one line per run, resumable)
and prints the scoring against each hypothesis."""

import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import release1_config
from mission.guidance import LANDMARK, MapCtx
from mission.planner import G_of, select
from sim.mission import fly_mission
from world.scenario import fixture

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results", "n5_scenes.jsonl")

CASES = ("drift_full", "drift_ce", "mirror_full", "mirror_ce")
SCEN = {"drift": "threat_drift", "mirror": "threat_drift_mirror"}
PASS_Y = 26000.0          # H5.2: "before passing the threat" (its southern edge)
MAX_T = 60 * 60


def run_case(args):
    case, seed = args
    cfg = release1_config()
    key, mode = case.split("_")
    sc = fixture(SCEN[key], cfg)
    ctx = MapCtx(sc.known(), cfg)
    (tz,) = sc.zones.threats
    done_y = float(tz.center[1] + tz.radius + 3000.0)

    def stop(t, s, agent):
        return s.y > done_y                      # truth past the threat's far side

    t0 = time.time()
    out = fly_mission(sc, mode=mode, seed=seed, cfg=cfg, decide="sample", max_time=MAX_T,
                      stop=stop)
    wall = time.time() - t0
    m = out["m"]
    decs = out["decisions"]
    edge_b = np.hypot(m[:, 0] - tz.center[0], m[:, 1] - tz.center[1]) - tz.radius
    edge_t = np.hypot(out["x"] - tz.center[0], out["y"] - tz.center[1]) - tz.radius
    rec = {"case": case, "seed": seed, "scenario": sc.name, "mode": mode,
           "outcome": out["outcome"], "t_end": out["t_end"], "wall": wall,
           "passed": out["outcome"] == "stopped",
           "threat_dwell": float(out["threat_dwell"]),
           "min_edge_belief": float(edge_b.min()), "min_edge_truth": float(edge_t.min()),
           "pos_error_end": float(math.hypot(out["x"][-1] - m[-1][0], out["y"][-1] - m[-1][1])),
           "mean_decision_s": float(np.mean([d["time"] for d in decs])) if decs else None,
           "decisions": [{"t": d["t"], "action": d["action"], "x": d["x"], "y": d["y"],
                          "p": float(d["marginals"][mode][d["action"]]),
                          "sigma": float(np.linalg.det(d["P"][:2, :2]) ** 0.25)}
                         for d in decs]}
    lm = [d for d in decs if d["action"] == LANDMARK and d["y"] < PASS_Y]
    rec["landmark_before_threat"] = bool(lm)
    flip = None
    if lm and mode == "full":
        d = lm[0]
        T = d["terms"]
        G = G_of(T, "full") - T["full"]["c_threat"] + T["ce"]["c_threat"]
        _, marg = select(d["plans"], G, cfg.mission.gamma, d["lnE"])
        flip = int(np.argmax(marg)) != LANDMARK
    rec["flip_without_covariance"] = flip
    return rec


def score(recs):
    by = {}
    for r in recs:
        by.setdefault(r["case"], []).append(r)
    L = []

    def dwell(case):
        return {r["seed"]: r["threat_dwell"] for r in by.get(case, [])}

    for c in CASES:
        rs = by.get(c, [])
        if rs:
            L.append(f"{c}: n={len(rs)} passed {sum(r['passed'] for r in rs)}, dwell>0 in "
                     f"{sum(r['threat_dwell'] > 0 for r in rs)}, dwell mean "
                     f"{np.mean([r['threat_dwell'] for r in rs]):.0f} s, min truth edge "
                     f"{np.median([r['min_edge_truth'] for r in rs]):.0f} m median, "
                     f"Landmark before y=26 km {sum(r['landmark_before_threat'] for r in rs)}")
    f, c = dwell("drift_full"), dwell("drift_ce")
    if f and c:
        p = sorted(set(f) & set(c))
        d = [c[s] - f[s] for s in p]
        L.append(f"H5.1: CE dwell > 0 in {sum(v > 0 for v in c.values())}/{len(c)} (>= 6/10); "
                 f"full dwell = 0 in {sum(v == 0 for v in f.values())}/{len(f)} (>= 8/10); "
                 f"paired CE - full mean {np.mean(d):+.0f} s over {len(p)}")
    rs = by.get("drift_full", [])
    if rs:
        ok = sum(r["landmark_before_threat"] or r["min_edge_belief"] >= 1500 for r in rs)
        fl = [r["flip_without_covariance"] for r in rs if r["flip_without_covariance"] is not None]
        L.append(f"H5.2: Landmark before the threat or believed margin >= 1.5 km in {ok}/{len(rs)} "
                 f"(>= 8/10); covariance-driven in {sum(fl)}/{len(fl)} Landmark cases (all)")
    for case in ("mirror_full", "mirror_ce"):
        d = dwell(case)
        if d:
            L.append(f"H5.3 {case}: dwell = 0 in {sum(v == 0 for v in d.values())}/{len(d)} "
                     f"(>= 8/10)")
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
            print(f"{r['case']} seed {r['seed']}: {r['outcome']} at {r['t_end'] / 60:.1f} min, "
                  f"dwell {r['threat_dwell']:.0f} s, {r['wall']:.0f} s wall", flush=True)
    for line in score(recs):
        print(line)
    return recs


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 10,
         int(sys.argv[2]) if len(sys.argv) > 2 else 2)
