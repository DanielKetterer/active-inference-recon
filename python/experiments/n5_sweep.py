"""N5: the spec's sweeps (H5.9, documentation/hypotheses.md; ruling ak).

Missions of about 90 minutes on the crossing family (world/scenario.py
generate_crossing): one jammed zone lies between the base and the high-prior
region. Agents full, goal-only, certainty-equivalent and lawnmower fly the
same seeds in every cell (paired); decisions are sampled.

Cells:
  A  wind 0, 10, 20, 25 m/s at the medium zone and 20% flow dropout
  B  zone small, medium, large x dropout 0, 20%, 50% at 20 m/s
A's 20 m/s cell is B's (medium, 20%) cell and is flown once.

Run:  python -m experiments.n5_sweep [n_seeds] [n_procs] [A|B|AB]
      python -m experiments.n5_sweep score
Writes documentation/results/n5_sweep_h59.jsonl (resumable, one line per run).
Sweep A's cells are queued first, so a partial run finishes A before B.
The pilot (seeds 1000 and up, full agent, manipulation check only) is
`python -m experiments.n5_sweep pilot [n_seeds] [n_procs]` and writes
n5_sweep_pilot.jsonl.
"""

import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

from config import Config, release1_config
from mission.lawnmower import LawnmowerAgent
from sim.mission import fly_mission
from world.scenario import generate_crossing

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "..", "..", "documentation", "results")
OUT = os.path.join(RESULTS, os.environ.get("N5_SWEEP_OUT", "n5_sweep_h59.jsonl"))
PILOT = os.path.join(RESULTS, "n5_sweep_pilot.jsonl")
AGENTS = ("lawnmower", "full", "goal_only", "ce")
PLANNERS = ("full", "goal_only", "ce")
PILOT_SEED0 = 1000


def cells(cfg=None):
    """[(sweep, zone m, wind m/s, dropout)], sweep A first, no duplicates."""
    sw = (cfg or Config()).sweep
    out = [("A", sw.base_zone, w, sw.base_dropout) for w in sw.winds]
    for z in sw.zone_sizes:
        for d in sw.dropouts:
            c = ("B", z, sw.base_wind, d)
            if not any(o[1:] == c[1:] for o in out):
                out.append(c)
    return out


def cell_key(zone, wind, dropout):
    return f"z{zone / 1000:g}_w{wind:g}_d{dropout:g}"


def run_case(args):
    agent_name, seed, zone, wind, dropout, pilot = args
    cfg = release1_config()
    sc = generate_crossing(seed, cfg, across=zone, wind_speed=wind, flow_dropout=dropout)
    t0 = time.time()
    max_time = 3 * cfg.sweep.mission_minutes * 60
    if agent_name == "lawnmower":
        out = fly_mission(sc, cfg=cfg, seed=seed, agent=LawnmowerAgent(sc.known(), cfg),
                          max_time=max_time)
    else:
        out = fly_mission(sc, mode=agent_name, seed=seed, cfg=cfg, decide="sample",
                          max_time=max_time)
    zone_poly = sc.zones.jammed[0]
    xs, ys = out["x"], out["y"]
    zone_share = float(np.mean([zone_poly.contains(x, y) for x, y in zip(xs, ys)])) if len(xs) else 0.0
    rec = {"agent": agent_name, "seed": seed, "cell": cell_key(zone, wind, dropout),
           "zone": zone, "wind": wind, "dropout": dropout, "zone_share": zone_share,
           "wall": time.time() - t0}
    if pilot:
        return rec                       # the pilot records the manipulation check only
    fuel_used = float(out["fuel_end"])
    reserve = float(cfg.mission.fuel_reserve * sc.fuel_budget)
    dwell = float(out["threat_dwell"])
    failure = (out["outcome"] != "returned") or dwell > cfg.mission.threat_dwell_limit
    probs = out["search_map"].cell_probs()
    truth = {tuple(t) for t in sc.targets}
    conf = [(int(c), int(r)) for r, c in zip(*np.nonzero(probs >= cfg.mission.confirm_threshold))]
    m = out["m"]
    rec.update({
        "outcome": out["outcome"], "failure": bool(failure), "t_end": float(out["t_end"]),
        "n_targets": out["n_targets"], "targets_detected": len(out["true_targets_detected"]),
        "confirmed_true": sum(c in truth for c in conf),
        "confirmed_false": sum(c not in truth for c in conf),
        "threat_dwell": dwell, "fuel_used": fuel_used,
        "fuel_margin": float(sc.fuel_budget - fuel_used - reserve),
        "pos_error_end": float(math.hypot(xs[-1] - m[-1][0], ys[-1] - m[-1][1])),
        "n_decisions": len(out["decisions"])})
    return rec


def _load(path):
    recs = []
    if os.path.exists(path):
        with open(path) as fh:
            recs = [json.loads(line) for line in fh if line.strip()]
    return recs


def _run(jobs, path, procs):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with Pool(procs) as pool:
        for r in pool.imap_unordered(run_case, jobs):
            with open(path, "a") as fh:
                fh.write(json.dumps(r) + "\n")
            print(f"{r['cell']} {r['agent']} seed {r['seed']}: zone share "
                  f"{r['zone_share']:.1%}, {r['wall']:.0f} s wall", flush=True)


def main(n_seeds=50, procs=2, which="AB"):
    done = {(r["agent"], r["seed"], r["cell"]) for r in _load(OUT)}
    jobs = []
    for sweep, z, w, d in cells():
        if sweep not in which:
            continue
        for s in range(n_seeds):
            for a in AGENTS:
                if (a, s, cell_key(z, w, d)) not in done:
                    jobs.append((a, s, z, w, d, False))
    print(f"{len(jobs)} missions to fly", flush=True)
    _run(jobs, OUT, procs)
    for line in score(_load(OUT)):
        print(line)


def pilot(n_seeds=6, procs=2):
    """Manipulation check only, on seeds outside the sweep, before any sweep run."""
    sw = Config().sweep
    done = {(r["seed"], r["cell"]) for r in _load(PILOT)}
    combos = [(sw.base_zone, sw.base_wind, sw.base_dropout),
              (min(sw.zone_sizes), sw.base_wind, sw.base_dropout),
              (max(sw.zone_sizes), sw.base_wind, sw.base_dropout)]
    jobs = [("full", PILOT_SEED0 + s, z, w, d, True) for (z, w, d) in combos
            for s in range(n_seeds) if (PILOT_SEED0 + s, cell_key(z, w, d)) not in done]
    _run(jobs, PILOT, procs)
    recs = _load(PILOT)
    for z, w, d in combos:
        k = cell_key(z, w, d)
        v = [r["zone_share"] for r in recs if r["cell"] == k]
        if v:
            print(f"pilot {k}: median zone share {np.median(v):.1%} over {len(v)} "
                  f"(floor {sw.min_zone_share:.0%})")


# ------------------------------------------------------------------ statistics
def boot_ci(diffs, n_boot=None, seed=0, stat=np.mean):
    """Percentile bootstrap 95% interval for a statistic of paired differences."""
    d = np.asarray(diffs, dtype=float)
    if len(d) == 0:
        return float("nan"), float("nan"), float("nan")
    n_boot = n_boot or Config().sim.bootstrap
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(d), size=(n_boot, len(d)))
    bs = stat(d[idx], axis=1)
    return float(stat(d)), float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))


def paired(recs, cell, a, b, key):
    A = {r["seed"]: r[key] for r in recs if r["cell"] == cell and r["agent"] == a}
    B = {r["seed"]: r[key] for r in recs if r["cell"] == cell and r["agent"] == b}
    s = sorted(set(A) & set(B))
    return [float(A[x]) - float(B[x]) for x in s]


def score(recs):
    L = []
    recs = [r for r in recs if "failure" in r]
    for sweep, z, w, d in cells():
        k = cell_key(z, w, d)
        rs = [r for r in recs if r["cell"] == k]
        if not rs:
            continue
        L.append(f"[{sweep}] {k}")
        for a in AGENTS:
            v = [r for r in rs if r["agent"] == a]
            if not v:
                continue
            det = np.array([r["targets_detected"] for r in v])
            dw = np.array([r["threat_dwell"] for r in v])
            L.append(f"  {a:9s} n={len(v):2d} detected med {np.median(det):.1f} worst10 "
                     f"{np.percentile(det, 10):.1f}; confirmed T/F {sum(r['confirmed_true'] for r in v)}"
                     f"/{sum(r['confirmed_false'] for r in v)}; dwell med {np.median(dw):.0f} s "
                     f"worst10 {np.percentile(dw, 90):.0f} s; failures {sum(r['failure'] for r in v)}; "
                     f"fuel margin med {np.median([r['fuel_margin'] for r in v]):.1f} kg; "
                     f"zone share med {np.median([r['zone_share'] for r in v]):.1%}")
        for a, b in (("full", "goal_only"), ("full", "ce"), ("goal_only", "ce")):
            for key in ("targets_detected", "threat_dwell", "failure"):
                dd = paired(recs, k, a, b, key)
                if dd:
                    m, lo, hi = boot_ci(dd)
                    L.append(f"  {a} - {b} {key}: mean {m:+.3f} [{lo:+.3f}, {hi:+.3f}] (n={len(dd)})")
    return L


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "score":
        for line in score(_load(OUT)):
            print(line)
    elif args and args[0] == "pilot":
        pilot(int(args[1]) if len(args) > 1 else 6, int(args[2]) if len(args) > 2 else 2)
    else:
        main(int(args[0]) if len(args) > 0 else 50,
             int(args[1]) if len(args) > 1 else 2,
             args[2] if len(args) > 2 else "AB")
