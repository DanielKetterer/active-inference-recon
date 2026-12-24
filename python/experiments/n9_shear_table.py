"""N9: does an escape begun here save the stall margin? The shear half of the
reflex's look-up (model sec. 5.4, 8).

For every cell the shear belief holds and every distance to its core, two flights
of the 6-DOF aircraft down the approach in still air: go on, or start the
wind-shear escape there. The table holds the lowest airspeed over stall speed
from that point on, which is the reachable envelope the spec asks for, by hazard
rather than by position. One batch flies all cells at once.

    python -m experiments.n9_shear_table        # about 15 min on one core
"""

import copy
import os
import time

import numpy as np

from config import Config
from sim.approach import ApproachFlight

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "documentation", "results")
BEFORE, AFTER, STEP = 2400.0, 1000.0, 200.0        # start points, metres before and past the core
CORES = np.arange(0.0, 6001.0, 1000.0)              # along the approach: sets the height at the core
SETTLE = 1000.0                                     # flown before the first start point


def run_out(fl, name, seconds):
    """Lowest airspeed over stall speed for `seconds` more, counted while the
    aircraft is still short of the end of the approach."""
    low = np.full(fl.n, np.inf)
    for _ in range(round(seconds / fl.dt)):
        fl.step(name)
        low = np.where(fl.s < fl.cfg.approach.length, np.minimum(low, fl.ratio), low)
    return low


def main():
    cfg, t0 = Config(), time.time()
    r = cfg.reflex
    U, R, C = (a.ravel() for a in np.meshgrid(r.shear_strengths, r.shear_radii, CORES, indexing="ij"))
    starts = np.arange(-BEFORE, AFTER + 1, STEP)
    low, at = np.empty((2, len(starts), len(U))), np.empty((len(starts), len(U)))
    fl = ApproachFlight(cfg, U, R, C, start=C - BEFORE - SETTLE)
    for i, d in enumerate(starts):
        while (fl.s - C).mean() < d:
            fl.step(None)
        at[i] = fl.s - C                                            # headwind holds strong cells back
        left = (AFTER + 1500.0 - d) / fl.V                          # to well past the core
        for j, name in enumerate((None, "shear_escape")):
            low[j, i] = run_out(copy.deepcopy(fl), name, left)
        print(f"start {d:6.0f} m: margin kept, go on {np.mean(low[0, i] >= 1.2):.2f}, "
              f"escape {np.mean(low[1, i] >= 1.2):.2f}  ({time.time() - t0:.0f} s)", flush=True)
    low = np.minimum(low, 9.0)                                      # nothing left to fly
    for c in range(len(U)):
        for j in range(2):
            low[j, :, c] = np.interp(starts, at[:, c], low[j, :, c])
    shape = (2, len(starts), len(r.shear_strengths), len(r.shear_radii), len(CORES))
    np.savez_compressed(os.path.join(OUT, "n9_shear_table.npz"), starts=starts, strengths=r.shear_strengths,
                        radii=r.shear_radii, cores=CORES, low=low.reshape(shape))


if __name__ == "__main__":
    main()
