"""Fly one mission on two checkouts and check the behaviour is identical.

Guard for merges that touch code a running sweep imports (used for N7 on
Dec 20 2026; required for N6's replay hooks). Each checkout flies the same
20-minute crossing mission (zone 20 km, wind 20 m/s, 50% flow dropout, seed
1001, outside the sweeps' seeds) with the full agent; the script compares
positions, fuel and decisions. Decision records carry a wall-clock `time`
field, which is ignored.

    git worktree add ../recon-main main
    python tools/same_mission.py ../recon-main .
"""

import json
import os
import subprocess
import sys

FLY = r'''
import sys, os, json, numpy as np
root = sys.argv[1]
sys.path.insert(0, os.path.join(root, "python"))
os.chdir(os.path.join(root, "python"))
from config import Config
from sim.mission import fly_mission
from world.scenario import generate_crossing
cfg = Config()
sc = generate_crossing(1001, cfg, across=20000.0, wind_speed=20.0, flow_dropout=0.5)
out = fly_mission(sc, mode="full", seed=1001, cfg=cfg, decide="sample", max_time=1200.0)
def clean(d):
    return {k: (np.asarray(v).tolist() if hasattr(v, "shape") else repr(v))
            for k, v in d.items() if k != "time"}
print(json.dumps({"x": np.asarray(out["x"]).tolist(), "y": np.asarray(out["y"]).tolist(),
                  "fuel": float(out["fuel_end"]),
                  "decisions": [clean(d) for d in out["decisions"]]}))
'''


def fly(root):
    r = subprocess.run([sys.executable, "-c", FLY, os.path.abspath(root)],
                       capture_output=True, text=True, check=True)
    return json.loads(r.stdout.strip().splitlines()[-1])


def main(a, b):
    A, B = fly(a), fly(b)
    same = (A["x"] == B["x"] and A["y"] == B["y"] and A["fuel"] == B["fuel"]
            and A["decisions"] == B["decisions"])
    print(f"positions {'same' if A['x'] == B['x'] and A['y'] == B['y'] else 'DIFFER'}, "
          f"fuel {A['fuel']} vs {B['fuel']}, decisions {len(A['decisions'])} vs "
          f"{len(B['decisions'])} {'same' if A['decisions'] == B['decisions'] else 'DIFFER'}")
    print("IDENTICAL" if same else "NOT IDENTICAL")
    return 0 if same else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
