"""The checks of ruling cn's fuel fix (hypotheses.md, "The fuel fix").

    cd python && python ../tools/fuel_fix_check.py run 2     # resumable
    cd python && python ../tools/fuel_fix_check.py report

Version "co" flies with both fixes, cn and co; it is not in the default set:

    cd python && python ../tools/fuel_fix_check.py run 2 co

Every flight of parts "n5" and "calm" is flown twice, with the added charge
("cn") and without it ("old"). Part "traced" is flown with it only: without it
these missions are N8's own rows.
"""

import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "python"))
RES = os.path.join(ROOT, "documentation", "results")
OUT = os.path.join(RES, "fuel_fix.jsonl")
TRACED = ((28, "link"), (43, "link"), (95, "link"), (29, "cut"), (46, "cut"))
CALM = range(1000, 1020)


def n5_failures():
    with open(os.path.join(RES, "n5_sweep_h59.jsonl")) as fh:
        return [(r["cell"], r["agent"], r["seed"], r["zone"], r["wind"], r["dropout"]) for r in map(json.loads, fh)
                if r["agent"] != "lawnmower" and r["outcome"] == "fuel_exhausted"]


def jobs(version="cn"):
    if version == "co":
        return [j[:3] + ("co",) for j in jobs() if j[3] == "cn"]
    return [("traced", s, arm, "cn") for s, arm in TRACED] \
        + [("n5", s, f"{cell}|{agent}", v) for cell, agent, s, *_ in n5_failures() for v in ("old", "cn")] \
        + [("calm", s, "full", v) for s in CALM for v in ("old", "cn")]


def fly(job):
    from config import Config, release1_config
    from experiments.n8_pilot import mission_scenario
    from mission.guidance import RETURN
    from sim.mission import fly_mission
    from sim.traffic import MissionTraffic
    from world.scenario import generate_crossing
    part, seed, what, version = job
    cfg = release1_config() if part == "n5" else Config()
    cfg.mission.cost_reserve_used = 0.0 if version == "old" else 50.0
    cfg.mission.return_runout = 2.5 if version == "co" else 2.0
    traffic, mode = None, "full"
    if part == "n5":
        cell, mode = what.split("|")
        zone, wind, drop = next(q[3:] for q in n5_failures() if q[:3] == (cell, mode, seed))
        sc = generate_crossing(seed, cfg, across=zone, wind_speed=wind, flow_dropout=drop)
    else:
        sc = mission_scenario(seed, cfg)
        if part == "traced":
            traffic = MissionTraffic(sc, cfg, seed, link=what == "link")
    r = fly_mission(sc, mode, seed, cfg, traffic=traffic, max_time=8 * 3600.0)
    reserve = cfg.mission.fuel_reserve * sc.fuel_budget
    low = [np.ptp(q["terms"][mode]["c_fuel"]) < 1e-6 and q["terms"][mode]["c_fuel"].min() > 49.9 for q in r["decisions"]]
    return dict(part=part, seed=seed, what=what, version=version, outcome=r["outcome"], t_end=float(r["t_end"]),
                landed_with=float((sc.fuel_budget - r["fuel_end"]) / reserve), targets=len(r["true_targets_detected"]),
                threat_dwell=float(r["threat_dwell"]), decisions=len(r["decisions"]), blind_decisions=int(np.sum(low)),
                returned=r["decisions"][-1]["action"] == RETURN)


def rows():
    if not os.path.exists(OUT):
        return []
    with open(OUT) as fh:
        return [json.loads(line) for line in fh]


def run(procs, version="cn"):
    done = {(r["part"], r["seed"], r["what"], r["version"]) for r in rows()}
    todo = [j for j in jobs(version) if j not in done]
    print(len(todo), "of", len(jobs(version)), "to fly", flush=True)
    with ProcessPoolExecutor(procs) as ex:
        for f in as_completed([ex.submit(fly, j) for j in todo]):
            with open(OUT, "a") as fh:
                fh.write(json.dumps(f.result()) + "\n")


def report():
    R = {(r["part"], r["seed"], r["what"], r["version"]): r for r in rows()}
    print(len(R), "of", len(jobs()) + len(jobs("co")), "flown. Fuel on landing is a share of the 10% reserve (1 = all of it).")
    for part in ("traced", "n5"):
        for (p, s, w, v), r in sorted(R.items()):
            if p == part:
                print(f"  {part} {s} {w} {v}: {r['outcome']}, lands with {r['landed_with']:.2f}, targets {r['targets']}, "
                      f"decisions with no fuel difference {r['blind_decisions']}")
    both = [s for s in CALM if all(("calm", s, "full", v) in R for v in ("old", "cn"))]
    if both:
        for v in ("old", "cn"):
            q = [R["calm", s, "full", v] for s in both]
            print(f"  calm {v}: {sum(r['outcome'] != 'returned' for r in q)} of {len(q)} not returned; lands with "
                  f"{min(r['landed_with'] for r in q):.2f} at least, median {np.median([r['landed_with'] for r in q]):.2f}; "
                  f"targets {np.mean([r['targets'] for r in q]):.2f}; minutes {np.mean([r['t_end'] for r in q]) / 60:.1f}; "
                  f"threat dwell {np.mean([r['threat_dwell'] for r in q]):.0f} s")
        d = [R["calm", s, "full", "cn"]["targets"] - R["calm", s, "full", "old"]["targets"] for s in both]
        same = sum(R["calm", s, "full", "cn"]["t_end"] == R["calm", s, "full", "old"]["t_end"] for s in both)
        print("  calm, targets cn - old by seed:", d, "; flights of identical length:", same)

    co = [r for r in R.values() if r["version"] == "co"]
    if co:
        print(f"  both fixes: {sum(r['outcome'] == 'returned' for r in co)} of {len(co)} returned (of {len(jobs('co'))}); "
              f"lands with {min(r['landed_with'] for r in co):.2f} at least")
        for r in co:
            if r["part"] == "calm" and r["seed"] in both:
                c = R["calm", r["seed"], "full", "cn"]
                if r["t_end"] != c["t_end"]:
                    print(f"    calm {r['seed']}: {c['outcome']} -> {r['outcome']}, {r['t_end'] - c['t_end']:+.0f} s, "
                          f"targets {r['targets'] - c['targets']:+d}, lands with {c['landed_with']:.2f} -> {r['landed_with']:.2f}")


if __name__ == "__main__":
    report() if sys.argv[1] == "report" else run(*[int(a) if a.isdigit() else a for a in sys.argv[2:]])
