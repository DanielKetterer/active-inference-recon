"""Fly one mission on two checkouts and check the behaviour is identical.

Guard for merges that touch code a running sweep imports (used for N7 on
Dec 20 2026; required for N6's replay hooks). Each checkout flies the same
20-minute crossing mission (zone 20 km, wind 20 m/s, 50% flow dropout, seed
1001, outside the sweeps' seeds) with each planning agent (full, goal_only,
ce; name fewer after the two paths); the script compares positions, fuel and
decisions. Decision records carry a wall-clock `time`
field, which is ignored.

    git worktree add ../recon-main main
    python tools/same_mission.py ../recon-main .          # all three agents
    python tools/same_mission.py ../recon-main . full     # one
"""

import json
import os
import subprocess
import sys

FLY = r'''
import sys, os, json, numpy as np
root, mode = sys.argv[1], sys.argv[2]
sys.path.insert(0, os.path.join(root, "python"))
os.chdir(os.path.join(root, "python"))
from config import Config
from sim.mission import fly_mission
from world.scenario import generate_crossing
cfg = Config()
sc = generate_crossing(1001, cfg, across=20000.0, wind_speed=20.0, flow_dropout=0.5)
out = fly_mission(sc, mode=mode, seed=1001, cfg=cfg, decide="sample", max_time=1200.0)
def clean(d):
    return {k: (np.asarray(v).tolist() if hasattr(v, "shape") else repr(v))
            for k, v in d.items() if k != "time"}
print(json.dumps({"x": np.asarray(out["x"]).tolist(), "y": np.asarray(out["y"]).tolist(),
                  "fuel": float(out["fuel_end"]),
                  "decisions": [clean(d) for d in out["decisions"]]}))
'''


def fly(root, mode):
    r = subprocess.run([sys.executable, "-c", FLY, os.path.abspath(root), mode],
                       capture_output=True, text=True, check=True)
    return json.loads(r.stdout.strip().splitlines()[-1])


def main(a, b, modes=("full", "goal_only", "ce")):
    ok = True
    for mode in modes:
        A, B = fly(a, mode), fly(b, mode)
        track = A["x"] == B["x"] and A["y"] == B["y"]
        decs = A["decisions"] == B["decisions"]
        same = track and decs and A["fuel"] == B["fuel"]
        ok &= same
        print(f"{mode}: positions {'same' if track else 'DIFFER'}, fuel {A['fuel']} vs "
              f"{B['fuel']}, decisions {len(A['decisions'])} vs {len(B['decisions'])} "
              f"{'same' if decs else 'DIFFER'}", flush=True)
    print("IDENTICAL" if ok else "NOT IDENTICAL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2], tuple(sys.argv[3:]) or ("full", "goal_only", "ce")))
