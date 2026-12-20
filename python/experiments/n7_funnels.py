"""N7: precompute the emergency maneuver funnels offline and report coverage.

Builds one funnel per maneuver at cruise speed and mission altitude, at
closure mass and at MTOW, under moderate turbulence (sec. 11 at), from
sixdof.funnel_runs runs (split-conformal: half fit, half calibrate). Then
flies fresh runs (seeds never used in the build) under moderate, light and
calm air and reports the share inside each funnel (N7 test 5 asks >= 95%).

Writes results/n7_funnels.npz (funnels, for N9's lookup) and
results/n7_funnels.json (the coverage table, saturation and end states).

Run:  python -m experiments.n7_funnels [runs]     (about 2 min on 2 cores)
"""

import json
import os
import sys
import time

import numpy as np

from config import Config
from aircraft.maneuvers import REPERTOIRE, build_funnel, fly_maneuver

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "documentation", "results")
BUILD_SEED, FRESH_SEED = 7001, 7002


def main(runs=None):
    cfg = Config()
    runs = runs or cfg.sixdof.funnel_runs
    masses = {"closure": cfg.airframe.mass_mtow - cfg.propulsion.closure_mass_fraction
              * cfg.airframe.fuel_capacity, "mtow": cfg.airframe.mass_mtow}
    arrays, table = {}, []
    t0 = time.time()
    for mname, mass in masses.items():
        for name in REPERTOIRE:
            f, out = build_funnel(name, cfg=cfg, mass=mass, runs=runs, seed=BUILD_SEED)
            arrays.update(f.to_arrays(f"{mname}/{name}"))
            row = {"mass": mname, "maneuver": name, "radius": f.radius,
                   "surface_saturated_share": f.surface_saturated_share,
                   "throttle_saturated_share": f.throttle_saturated_share,
                   "aileron_position_s": float(out["log"].pos_time[:, 0].mean()),
                   "elevator_position_s": float(out["log"].pos_time[:, 1].mean()),
                   "end_mean_along_cross_climb": f.mean[-1].round(1).tolist(),
                   "end_std": np.sqrt(np.diag(f.cov[-1])).round(1).tolist(),
                   "end_airspeed": float(out["hist"]["Va"][-1].mean()),
                   "max_alpha_deg": float(np.degrees(out["hist"]["alpha"].max()))}
            for inten in ("moderate", "light", "calm"):
                n = runs if inten == "moderate" else runs // 2
                fresh = fly_maneuver(name, n, cfg=cfg, mass=mass, intensity=inten,
                                     seed=FRESH_SEED)
                row[f"inside_{inten}"] = float(f.contains(fresh["track"]).mean())
            table.append(row)
            print(f"{mname:8s} {name:13s} r={f.radius:5.2f} inside mod/light/calm "
                  f"{row['inside_moderate']:.3f}/{row['inside_light']:.3f}/"
                  f"{row['inside_calm']:.3f}  end {row['end_mean_along_cross_climb']} "
                  f"V {row['end_airspeed']:.1f}  ({time.time() - t0:.0f} s)", flush=True)
    os.makedirs(OUT, exist_ok=True)
    np.savez_compressed(os.path.join(OUT, "n7_funnels.npz"), **arrays)
    with open(os.path.join(OUT, "n7_funnels.json"), "w") as fh:
        json.dump({"runs": runs, "build_seed": BUILD_SEED, "fresh_seed": FRESH_SEED,
                   "turbulence_built": cfg.sixdof.funnel_turbulence,
                   "T": cfg.sixdof.funnel_T, "rows": table}, fh, indent=1)
    worst = min(min(r["inside_moderate"], r["inside_light"], r["inside_calm"]) for r in table)
    print(f"worst coverage {worst:.3f} (test 5 needs 0.95)")


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else None)
