"""N8 fixture "keep it in view" (spec test; ruling bu; H8.7).

An intruder abeam starts a turn. Until its intent resolves (one intent's
probability in the agent's own tracker first reaches 0.9), does the aircraft
keep it inside the field of regard?

    python -m experiments.n8_scene            # 10 scored seeds, all agents
"""

import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from config import Config
from sim.encounter import fly
from tactical.agent import MODES
from world.traffic import Intruder, LEFT

OUT = os.path.join(os.path.dirname(__file__), "..", "..", "documentation", "results",
                   "n8_scene.jsonl")
RESOLVED = 0.9
# start (m, relative to the aircraft), heading, speed, intent
SCENE = dict(pos=(700.0, 4200.0), psi=-math.pi / 2, speed=90.0, intent=LEFT)
DURATION = 40.0


def intruder(cfg, scene=None):
    sc = scene or SCENE
    h = cfg.atmosphere.altitude
    a = Intruder((*sc["pos"], h), sc["psi"], sc["speed"], h, np.random.default_rng(0), cfg,
                 sc["intent"])
    a.left = 1e9                                  # one intent, held: only the noise differs
    return a


def run(mode, seed, scene=None, cfg=None):
    cfg = cfg or Config()
    r = fly(intruder(cfg, scene), mode, cfg, seed, duration=DURATION, log=True)
    log = r.pop("log")
    at = next((i for i, v in enumerate(log) if v["mu"] is not None and v["mu"].max() >= RESOLVED), None)
    upto = log[: (len(log) if at is None else at + 1)]
    blind = next((v["t"] for v in upto if not v["seen"]), None)
    return dict(r, resolved=None if at is None else log[at]["t"], blind_before=blind,
                held=at is not None and blind is None, prims=[v["prim"] for v in log])


def _job(a):
    return run(*a)


def main(seeds=range(10)):
    jobs = [(m, s) for m in MODES for s in seeds]
    with ProcessPoolExecutor() as ex:
        rows = list(ex.map(_job, jobs))
    with open(OUT, "w") as fh:
        for r in rows:
            fh.write(json.dumps(r, default=float) + "\n")
    for m in MODES:
        R = [r for r in rows if r["mode"] == m]
        print(f"{m:8s} kept it in view until resolved {sum(r['held'] for r in R)}/{len(R)}; lost sight "
              f"before {sum(r['blind_before'] is not None for r in R)}/{len(R)}")


if __name__ == "__main__":
    sys.exit(main())
