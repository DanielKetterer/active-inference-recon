"""N8, in place of the vetoed ruling bw: does the tracker's approximation ever
change what the planner does? The IMM keeps four Gaussians. Here a filter that
merges only sequences agreeing on their last 5 intents runs on the same
returns, and both beliefs go to the same planner. Pilot seeds, aircraft holding
course; reports choices only, no separation outcomes. From python/:

    python ../tools/n8_belief_check.py [encounters]     # a few minutes
"""
import math
import os
import sys

sys.path.insert(0, os.getcwd())
import numpy as np                                                       # noqa: E402

from aircraft.guidance_height import HeightState                         # noqa: E402
from config import Config                                                # noqa: E402
from estimation.traffic_imm import (TrafficIMM, initial, kalman_update, mode_dynamics,   # noqa: E402
                                    to_position, transition_matrix)
from sensors import Truth                                                # noqa: E402
from sensors.traffic import TrafficSensor                                # noqa: E402
from tactical.planner import NAMES, Reference, TacticalPlanner           # noqa: E402
from world.traffic import encounter                                      # noqa: E402

DEPTH = 5


def merge(w, m, P, groups):
    """Moment-match rows into `groups` equal groups along the first axis."""
    k = len(w) // groups
    w, m, P = w.reshape(k, groups), m.reshape(k, groups, 6), P.reshape(k, groups, 6, 6)
    s = np.maximum(w.sum(0), 1e-300)
    q = w / s
    mm = np.einsum("ok,oka->ka", q, m)
    d = m - mm
    return s, mm, np.einsum("ok,okab->kab", q, P) + np.einsum("ok,oka,okb->kab", q, d, d)


def near_exact(cfg, zs):
    """Belief after the last second of zs (a return, or None where missed),
    as four weighted Gaussians: exact weights and moments, merged once."""
    (F, Q), Pi = mode_dynamics(cfg, 1.0), transition_matrix(cfg, 1.0)
    m, P = initial(cfg, *zs[0])
    w, m, P = np.full(4, 0.25), np.repeat(m[None], 4, 0), np.repeat(P[None], 4, 0)
    for z in zs[1:]:
        if len(w) == 4 ** DEPTH:
            w, m, P = merge(w, m, P, 4 ** (DEPTH - 1))
        last = np.arange(len(w)) % 4
        w = (w[:, None] * Pi[last]).ravel()
        m = np.einsum("jab,kb->kja", F, m).reshape(-1, 6)
        P = (F[None] @ P[:, None] @ np.swapaxes(F, 1, 2)[None] + Q[None]).reshape(-1, 6, 6)
        if z is not None:
            m, P, ll = kalman_update(m, P, *z)
            w = w * np.exp(ll - ll.max())
        w = w / w.sum()
    w, m, P = merge(w, m, P, 4)
    f = TrafficIMM(*zs[0], cfg=cfg)
    f.mu, f.m, f.P = w / w.sum(), m, P
    return f


def main(n=30):
    cfg = Config()
    V, h = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    ref, planner = Reference(0.0, 0.0, 0.0, h, V), TacticalPlanner(cfg)
    rows = []
    for seed in range(1000, 1000 + n):
        a, zs, imm = encounter(seed, cfg).intruder(cfg), [], None
        sensor = TrafficSensor(cfg, np.random.default_rng([seed, 9]))
        for t in range(31):
            own = np.array([V * t, 0.0, h])
            got = sensor.read(Truth(float(t), own[0], 0.0, V, 0.0, 0.0, np.zeros(2), h=h,
                                    intruders=[(0, a.pos.copy(), a.velocity)]))
            z = to_position(cfg, got[0], own, 0.0) if got else None
            if imm is None:
                if z is not None:
                    imm = TrafficIMM(*z, cfg=cfg)
                    zs = [z]
            else:
                imm.predict(1.0)
                if z is not None:
                    imm.update(*z)
                zs.append(z)
            if t in (10, 20, 30) and imm is not None:
                s, best = HeightState(own[0], 0.0, V, 0.0, 0.0, h=h), near_exact(cfg, zs)
                r1, r2 = (planner.decide(s, ref, [f], "full")[1] for f in (imm, best))
                i, j = r1["best"], r2["best"]
                rows.append((t, np.abs(imm.mu - best.mu).max(), r1["plans"][i][0] != r2["plans"][j][0],
                             r2["G"][i] - r2["G"][j]))
            for _ in range(10):
                a.step(0.1)
    r = np.array(rows, float)
    print(f"{len(r)} decisions in {n} encounters ({NAMES[0]} to {NAMES[-1]})")
    print(f"largest intent error: mean {r[:, 1].mean():.4f}, worst {r[:, 1].max():.3f}")
    print(f"a different first action: {int(r[:, 2].sum())} of {len(r)} ({r[:, 2].mean():.0%})")
    print(f"what the tracker's choice gives up, judged on the near-exact belief (nats): mean "
          f"{r[:, 3].mean():.4f}, worst {r[:, 3].max():.3f}")
    d = r[r[:, 2] > 0]
    if len(d):
        print(f"  where the action differs: mean {d[:, 3].mean():.4f}, worst {d[:, 3].max():.3f}")


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 30)
