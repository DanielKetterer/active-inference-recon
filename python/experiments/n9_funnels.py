"""N9: maneuver funnels on a grid of mass, airspeed, starting bank and starting
climb rate (reflex/funnels.py; proposed ruling cv), at mission altitude under
moderate turbulence. Then flies fresh flights from states off the grid and
compares where they go with what the look-up says.

    python -m experiments.n9_funnels            # about 15 min on one core
    python -m experiments.n9_funnels check      # the comparison only
"""

import copy
import json
import os
import sys
import time

import numpy as np

from aircraft.maneuvers import REPERTOIRE
from config import Config
from reflex.funnels import PATH, RISES, FunnelGrid, climb_rate, fly_from, grid_masses, lead_in

BUILD_SEED, FRESH_SEED = 9201, 9202


def main():
    cfg, t0 = Config(), time.time()
    r, n, rows = cfg.reflex, cfg.reflex.funnel_paths, []
    M, S = grid_masses(cfg), r.funnel_speeds
    K = round(cfg.sixdof.funnel_T / cfg.sixdof.funnel_dt) + 1
    mean = np.empty((len(M), len(S), 2, 3, len(REPERTOIRE), K, 3))
    cov, climbs = np.empty(mean.shape + (3,)), np.zeros(3)
    for i, mass in enumerate(M):
        for j, V in enumerate(S):
            for b in range(2):
                for c, rise in enumerate(RISES):
                    state = lead_in(cfg, mass, V, b * r.funnel_bank, rise * r.funnel_rise, n, BUILD_SEED)
                    climbs[c] += climb_rate(state[4]) / (2 * len(M) * len(S))
                    for a, name in enumerate(REPERTOIRE):
                        t, tr = fly_from(cfg, name, copy.deepcopy(state))
                        m = tr.mean(1)
                        d = tr - m[:, None]
                        mean[i, j, b, c, a] = m
                        cov[i, j, b, c, a] = np.einsum("kni,knj->kij", d, d) / (n - 1) \
                            + np.eye(3) * cfg.sixdof.funnel_floor ** 2
            print(f"mass {mass:.0f} speed {V:.0f}  ({time.time() - t0:.0f} s)", flush=True)
    np.savez_compressed(PATH, t=t, mean=mean.astype(np.float32), cov=cov.astype(np.float32), climbs=climbs)
    print("climb rates of the grid", climbs.round(1))
    check(cfg)


def check(cfg, cases=8):
    """Off-grid states, against the look-up and against level-start funnels."""
    grid, rng, rows = FunnelGrid(cfg), np.random.default_rng(FRESH_SEED), []
    for k in range(cases):
        mass, V = rng.uniform(*grid.masses[[0, -1]]), rng.uniform(*grid.speeds[[0, -1]])
        bank, rise = rng.uniform(-1, 1) * cfg.reflex.funnel_bank, rng.uniform(-1, 1) * cfg.reflex.funnel_rise
        state = lead_in(cfg, mass, V, bank, rise, 40, FRESH_SEED + k)
        climb = climb_rate(state[4])
        aware, level = grid.at(mass, V, bank, climb)[0], grid.at(mass, V)[0]
        for a, name in enumerate(REPERTOIRE):
            t, tr = fly_from(cfg, name, copy.deepcopy(state))
            m, at = tr.mean(1), [int(np.argmin(np.abs(t - s))) for s in (5.0, 10.0)]
            rows.append(dict(mass=round(mass), V=round(V), bank=round(float(np.degrees(bank))), climb=round(climb, 1),
                             maneuver=name,
                             error=[round(float(np.linalg.norm(m[q] - aware[a, q])), 1) for q in at],
                             error_if_level=[round(float(np.linalg.norm(m[q] - level[a, q])), 1) for q in at]))
            print(rows[-1], flush=True)
    with open(os.path.join(os.path.dirname(PATH), "n9_funnels.json"), "w", encoding="utf8", newline="\n") as fh:
        json.dump(rows, fh, indent=1)


if __name__ == "__main__":
    check(Config()) if sys.argv[1:] == ["check"] else main()
