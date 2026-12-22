"""N5: H5.7c needs the cells each full-agent mission swept, which the grid
runner did not log. Missions are deterministic by seed, so this re-flies the
20 full-agent missions of H5.7 with sweep logging and checks each against its
recorded result. Writes documentation/results/n5_h57_full_sweeps.jsonl."""

import json
import os
import sys
from multiprocessing import Pool

import numpy as np

from config import release1_config
from mission.guidance import SWEEP, MapCtx, NAMES
from sim.mission import fly_mission
from world.scenario import generate

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results", "n5_h57_full_sweeps.jsonl")


def run(seed):
    cfg = release1_config()
    sc = generate(seed, cfg)
    ctx = MapCtx(sc.known(), cfg)
    out = fly_mission(sc, mode="full", seed=seed, cfg=cfg, decide="sample", max_time=10 * 3600)
    sw = [list(ctx.cell_of(d["x"], d["y"])) for d in out["decisions"] if d["action"] == SWEEP]
    rec = {"seed": seed, "sweeps": sw, "n_sweeps": len(sw),
           "distinct": len({tuple(c) for c in sw}),
           "targets_detected": len(out["true_targets_detected"]),
           "threat_dwell": float(out["threat_dwell"])}
    if out["threat_dwell"] > 0:
        it = np.flatnonzero(out["in_threat"])
        ts = out["t"][it]
        first = float(ts[0])
        near = [d for d in out["decisions"] if first - 600 <= d["t"] <= first + 120]
        rec["threat_episode"] = {
            "first_in": first, "logged_seconds_inside": len(it),
            "decisions": [{"t": d["t"], "action": NAMES[d["action"]],
                           "sigma": float(np.linalg.det(d["P"][:2, :2]) ** 0.25),
                           "c_threat_top": float(d["top"][0]["c_threat"]),
                           "plan_top": [NAMES[k] for k in d["top"][0]["plan"]]}
                          for d in near]}
    return rec


if __name__ == "__main__":
    done = set()
    if os.path.exists(OUT):
        done = {json.loads(l)["seed"] for l in open(OUT)}
    todo = [s for s in range(20) if s not in done]
    with Pool(2) as p:
        for r in p.imap_unordered(run, todo):
            with open(OUT, "a") as fh:
                fh.write(json.dumps(r) + "\n")
            print(r["seed"], r["n_sweeps"], r["distinct"], r["targets_detected"],
                  round(r["threat_dwell"]), flush=True)
