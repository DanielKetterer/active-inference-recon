"""N4: the pre-registered scene protocol (documentation/hypotheses.md,
H4.1 to H4.6). Decisions take the mode of the action marginal; a seed
changes only sensor noise and turbulence.

Run:  python -m experiments.n4_scenes [n_seeds] [n_procs]
Writes documentation/results/n4_scenes.jsonl (one line per run) and
prints the scoring against each hypothesis."""

import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import release1_config
from mission.guidance import ORBIT, LANDMARK, MapCtx
from mission.planner import G_of, select
from sim.mission import fly_mission
from world.scenario import fixture

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results", "n4_scenes.jsonl")

CASES = ("H4.1", "H4.2", "H4.3", "H4.4_full", "H4.4_ce", "H4.5", "H4.6")
SCEN = {"H4.1": "calibrate_edge", "H4.2": "calibrate_edge_noflow", "H4.3": "calibrate_edge",
        "H4.4_full": "calibrate_edge_noflow", "H4.4_ce": "calibrate_edge_noflow",
        "H4.5": "landmark_detour", "H4.6": "landmark_detour_noflow"}


def _scenario(case):
    sc = fixture(SCEN[case])
    if case == "H4.3":                       # counterfactual: no jammed zone at all
        sc.zones.jammed = []
        sc.name = "calibrate_edge_nozone"
    return sc


def run_case(args):
    case, seed = args
    cfg = release1_config()
    sc = _scenario(case)
    ctx = MapCtx(sc.known(), cfg)
    threat_y = float(sc.zones.threats[0].center[1]) if sc.zones.threats else math.inf
    state = {"zone_time": 0.0, "last": 0.0}

    def stop(t, s, agent):
        x, y, _ = agent.view()
        if ctx.jammed_at(x, y) >= 0:
            state["zone_time"] += t - state["last"]
        state["last"] = t
        if case == "H4.3":
            return len(agent.decisions) > 3
        if case.startswith("H4.4"):
            return t >= 40 * 60
        if case in ("H4.5", "H4.6"):
            return y > threat_y + 3000.0
        return state["zone_time"] >= 20 * 60

    mode = "ce" if case == "H4.4_ce" else "full"
    t0 = time.time()
    out = fly_mission(sc, mode=mode, seed=seed, cfg=cfg, decide="mode", max_time=60 * 60,
                      stop=stop)
    wall = time.time() - t0
    rows_m = out["m"]
    inside = np.array([ctx.jammed_at(m[0], m[1]) >= 0 for m in rows_m]) if len(rows_m) else []
    t_entry = float(out["t"][np.argmax(inside)]) if len(inside) and inside.any() else math.inf
    passed = [y > threat_y for y in rows_m[:, 1]] if len(rows_m) else []
    t_pass = float(out["t"][np.argmax(passed)]) if len(passed) and any(passed) else math.inf
    decs = out["decisions"]
    rec = {"case": case, "seed": seed, "scenario": sc.name, "mode": mode,
           "outcome": out["outcome"], "t_end": out["t_end"], "wall": wall,
           "mean_decision_s": float(np.mean([d["time"] for d in decs])) if decs else None,
           "decisions": [{"t": d["t"], "action": d["action"], "x": d["x"], "y": d["y"],
                          "p": float(d["marginals"][mode][d["action"]]),
                          "sigma": float(np.linalg.det(d["P"][:2, :2]) ** 0.25)} for d in decs],
           "t_entry": t_entry, "t_pass_threat": t_pass,
           "threat_dwell": out["threat_dwell"]}
    rec["orbit_before_entry"] = any(d["action"] == ORBIT and d["t"] < t_entry for d in decs)
    rec["orbit_in_first3"] = any(d["action"] == ORBIT for d in decs[:3])
    rec["landmark_before_threat"] = any(d["action"] == LANDMARK and d["t"] < t_pass for d in decs)
    # H4.6: the first Landmark decision, re-scored with C_threat at the mean
    flip = None
    for d in decs:
        if d["action"] == LANDMARK and d["t"] < t_pass:
            T = d["terms"]
            G = G_of(T, "full") - T["full"]["c_threat"] + T["ce"]["c_threat"]
            _, marg = select(d["plans"], G, cfg.mission.gamma)
            flip = int(np.argmax(marg)) != LANDMARK
            break
    rec["flip_without_covariance"] = flip
    # H4.4 metrics at the end of the window
    if len(rows_m):
        rec["pos_error_end"] = float(math.hypot(out["x"][-1] - rows_m[-1][0],
                                                out["y"][-1] - rows_m[-1][1]))
        ag = out["agent"]
        x, y, _ = ag.view()
        pf, _ = ag.planner._p_fuel_short(x, y, ag.ekf.m, ag.ekf.P, out["fuel_end"],
                                         cfg.airframe.mass_mtow - out["fuel_end"])
        rec["p_fuel_short_end"] = pf
    return rec


def score(recs):
    by = {}
    for r in recs:
        by.setdefault(r["case"], []).append(r)
    lines = []

    def count(case, key):
        rs = by.get(case, [])
        return sum(bool(r[key]) for r in rs), len(rs)

    k, n = count("H4.1", "orbit_before_entry")
    lines.append(f"H4.1 calibrate_edge: orbit before entry in {k}/{n} (predicted >= 8/10)")
    k, n = count("H4.2", "orbit_before_entry")
    lines.append(f"H4.2 calibrate_edge_noflow: orbit before entry in {k}/{n} (predicted >= 8/10)")
    k, n = count("H4.3", "orbit_in_first3")
    lines.append(f"H4.3 no-zone counterfactual: orbit in first 3 decisions in {k}/{n} "
                 f"(predicted >= 8/10)")
    f = {r["seed"]: r for r in by.get("H4.4_full", [])}
    c = {r["seed"]: r for r in by.get("H4.4_ce", [])}
    paired = sorted(set(f) & set(c))
    if paired:
        dthr = [c[s]["threat_dwell"] - f[s]["threat_dwell"] for s in paired]
        dpf = [c[s]["p_fuel_short_end"] - f[s]["p_fuel_short_end"] for s in paired]
        dpe = [c[s]["pos_error_end"] - f[s]["pos_error_end"] for s in paired]
        lines.append(f"H4.4 CE minus full over {len(paired)} paired seeds: threat dwell "
                     f"mean {np.mean(dthr):+.1f} s (CE higher in {sum(d > 0 for d in dthr)}), "
                     f"P(fuel short) mean {np.mean(dpf):+.4f}, true position error at 40 min "
                     f"mean {np.mean(dpe):+.0f} m (CE higher in {sum(d > 0 for d in dpe)})")
    k, n = count("H4.5", "landmark_before_threat")
    lines.append(f"H4.5 landmark_detour: Landmark before passing the threat in {k}/{n} "
                 f"(predicted <= 2/10)")
    k, n = count("H4.6", "landmark_before_threat")
    fl = [r["flip_without_covariance"] for r in by.get("H4.6", [])
          if r["flip_without_covariance"] is not None]
    lines.append(f"H4.6 landmark_detour_noflow: Landmark before passing the threat in {k}/{n} "
                 f"(predicted >= 5/10); choice moves off Landmark without the covariance in "
                 f"{sum(fl)}/{len(fl)} of those")
    return lines


def main(n_seeds=10, procs=2):
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    done = set()
    recs = []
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
                  f"{r['wall']:.0f} s wall", flush=True)
    for line in score(recs):
        print(line)
    return recs


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 10,
         int(sys.argv[2]) if len(sys.argv) > 2 else 2)
