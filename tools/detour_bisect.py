"""Landmark detour bisection (Dec 21 2026; hypotheses.md, "Landmark detour:
what moved it"). Flies the H4.5 and H4.6 protocol of experiments/n4_scenes
on another checkout, optionally with Config.mission fields overridden, and
writes one JSON line per run with the planner's best and landmark plans at
each decision.

    python tools/detour_bisect.py <checkout> <label> <out.jsonl> ['{"cell_value_threat": false}'] [H4.5,H4.6] [10]
"""

import sys, os, json, dataclasses
root, label, out = sys.argv[1:4]
over = json.loads(sys.argv[4]) if len(sys.argv) > 4 else {}
cases = sys.argv[5].split(",") if len(sys.argv) > 5 else ["H4.5","H4.6"]
seeds = range(int(sys.argv[6])) if len(sys.argv) > 6 else range(10)
sys.path.insert(0, os.path.join(root, "python"))
os.environ["OMP_NUM_THREADS"] = "1"
import numpy as np
from multiprocessing import Pool
import experiments.n4_scenes as N
from config import Config
base_fly = N.fly_mission
LAST = {}
def cfg_with():
    c = Config()
    if hasattr(c, "hazards"): c.hazards.pricing = "flat"      # recorded before ruling be
    return dataclasses.replace(c, mission=dataclasses.replace(c.mission, **over)) if over else c
def fly(sc, **kw):
    kw["cfg"] = cfg_with()
    o = base_fly(sc, **kw)
    LAST["out"] = o
    return o
N.fly_mission = fly
def one(a):
    r = N.run_case(a)
    o = LAST["out"]; rows = []
    for d in o["decisions"]:
        T = d["terms"][o["mode"]] if o.get("mode") in d["terms"] else d["terms"]["full"]
        best = {}
        for i, p in enumerate(d["plans"]):
            k = int(p[0])
            if k not in best or d["G"][i] < d["G"][best[k]]: best[k] = i
        def rec(i): return {"plan":[int(v) for v in d["plans"][i]],"G":round(float(d["G"][i]),4),
                            "terms":{k:round(float(np.asarray(v)[i]),4) for k,v in T.items() if np.ndim(v)==1}}
        rows.append({"t":round(d["t"],1),"x":round(d["x"]),"y":round(d["y"]),"action":int(d["action"]),
                     "sigma":round(float(np.linalg.det(d["P"][:2,:2])**0.25),1),
                     "best":rec(int(np.argmin(d["G"]))),"landmark":rec(best[10]) if 10 in best else None,
                     "sweep":rec(best[8]) if 8 in best else None})
    r["label"] = label; r["detail"] = rows; r["detected"] = len(o.get("true_targets_detected", []))
    return r
if __name__ == "__main__":
    from mission import guidance, rollout, search_terms      # builds the C loops once
    N._scenario("H4.5")
    with Pool(2) as pool:
        for r in pool.imap_unordered(one, [(c,s) for c in cases for s in seeds]):
            open(out,"a").write(json.dumps(r, default=float)+"\n")
