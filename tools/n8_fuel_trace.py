"""Why N8's ablation missions ran out of fuel (hypotheses.md, "N8. Results").

    cd python && python ../tools/n8_fuel_trace.py 43 link      # re-flies one, 5 to 30 min
    cd python && python ../tools/n8_fuel_trace.py show         # the recorded traces

For each decision: the least fuel charge over all plans (50 nats means no plan
is cheaper than any other), the fuel left, and the fuel needed to fly straight
home in the true steady wind. Diagnostic only; nothing here is scored.
"""

import json
import os
import sys

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "python"))
OUT = os.path.join(ROOT, "documentation", "results", "n8_fuel_traces.jsonl")


def trace(seed, arm):
    from config import n8_config
    from experiments.n8_pilot import mission_scenario
    from sim.mission import fly_mission
    from sim.traffic import MissionTraffic
    cfg = n8_config()
    sc = mission_scenario(seed, cfg)
    tr = MissionTraffic(sc, cfg, seed, link=arm == "link")
    r = fly_mission(sc, "full", seed, cfg, traffic=tr, max_time=8 * 3600.0)
    flow, w, rows = float(r["fuel_end"]) / r["t_end"], np.array(sc.wind_steady), []
    for q in r["decisions"]:
        k = min(int(np.searchsorted(r["t"], q["t"])), len(r["t"]) - 1)
        v = np.array(sc.base) - [r["x"][k], r["y"][k]]
        d = float(np.hypot(*v))
        u = v / max(d, 1e-9)
        speed = float(w @ u) + (cfg.airframe.v_cruise ** 2 - float(w[0] * u[1] - w[1] * u[0]) ** 2) ** 0.5
        rows.append(dict(t=float(q["t"]), action=int(q["action"]), km=d / 1000,
                         cmin=float(np.min(q["terms"]["full"]["c_fuel"])),
                         left=float(sc.fuel_budget) - float(r["fuel"][k]), need=d / speed * flow))
    return dict(seed=seed, arm=arm, outcome=r["outcome"], t_end=float(r["t_end"]), met=tr.level.met, rows=rows)


def show():
    from mission.guidance import RETURN
    with open(OUT) as fh:
        for d in map(json.loads, fh):
            flat = [x for x in d["rows"] if x["cmin"] > 49.9]
            x = flat[0]
            print(f"{d['seed']} {d['arm']}: {d['outcome']}, met {d['met']}. At {x['t']:.0f} s no plan was cheaper than "
                  f"another: {x['left']:.1f} kg left, {x['need']:.1f} needed to get home from {x['km']:.1f} km. "
                  f"Of its {len(flat)} decisions from there on, {sum(q['action'] == RETURN for q in flat)} were to return.")


if __name__ == "__main__":
    if sys.argv[1] == "show":
        show()
    else:
        with open(OUT, "a") as fh:
            fh.write(json.dumps(trace(int(sys.argv[1]), sys.argv[2])) + "\n")
