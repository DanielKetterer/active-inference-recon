"""N9: fly hazard events with each reflex agent, one JSON line per flight.
Resumable: a job already in the file is skipped.

    python -m experiments.n9_runs pilot  OUT.jsonl [workers]

Pilot seeds start at 90000 and are never scored. Arms of one event share its
geometry, sensor noise and gusts.
"""

import json
import os
import sys
import time
from collections import defaultdict
from multiprocessing import Pool

from config import Config
from reflex.controller import AGENTS
from sim.approach import fly_approach
from sim.reflex_flight import fly_conflict
from world.hazards import conflict_event, shear_event

PILOT = 90000


def fly(job):
    kind, seed, hazard, onset, agent, theta, limit = job
    t0, cfg = time.time(), Config()
    if kind == "conflict":
        r = fly_conflict(conflict_event(seed, onset, hazard, cfg), agent, cfg, theta=theta, detect_range=limit)
        r["lost_out"] = r["breach"]
    else:
        e = shear_event(seed, hazard, cfg)
        r = fly_approach(seed, agent, cfg, strength=e.strength, radius=e.radius, core=e.core, theta=theta,
                         speed_loss=limit)
        r["lost_out"] = r["lost"]
    r.update(kind=kind, hazard=hazard, theta=theta, limit=limit, job=list(job), wall=round(time.time() - t0, 1))
    return r


def run(jobs, path, workers):
    done = set()
    if os.path.exists(path):
        with open(path, encoding="utf8") as fh:
            done = {json.dumps(json.loads(line)["job"]) for line in fh}
    todo = [j for j in jobs if json.dumps(list(j)) not in done]
    print(f"{len(jobs)} flights, {len(todo)} to go", flush=True)
    with Pool(workers) as pool, open(path, "a", encoding="utf8", newline="\n") as fh:
        for k, r in enumerate(pool.imap(fly, todo), 1):
            fh.write(json.dumps(r) + "\n")
            fh.flush()
            if k % 20 == 0:
                print(f"{k} of {len(todo)}", flush=True)


def table(path):
    """What happened, by kind, hazard, onset and agent."""
    d = defaultdict(list)
    with open(path, encoding="utf8") as fh:
        for line in fh:
            r = json.loads(line)
            d[r["kind"], not r["hazard"], r.get("onset") or 0, r["theta"] or 0, r["limit"] or 0,
              AGENTS[::-1].index(r["agent"])].append(r)
    print("kind      event    onset  agent    flights  lost out  activated  twice")
    for k, v in sorted(d.items()):
        ev = [r["events"] for r in v]
        print(f"{k[0]:9s} {'passing' if k[1] else 'hazard':8s} {k[2]:4.0f}   {AGENTS[::-1][k[5]]:8s} {len(v):5d} "
              f"{sum(r['lost_out'] for r in v):8d} {sum(bool(e) for e in ev):9d} {sum(len(e) > 1 for e in ev):8d}")


def pilot_jobs(n=16):
    jobs = [("conflict", PILOT + s, hz, on, a, None, None) for s in range(n)
            for hz, ons in ((True, (6.0, 8.0, 10.0, 12.0)), (False, (8.0, 12.0))) for on in ons for a in AGENTS]
    return jobs + [("shear", PILOT + s, hz, None, a, None, None) for s in range(n) for hz in (True, False)
                   for a in AGENTS]


if __name__ == "__main__":
    what, out = sys.argv[1:3]
    if what == "pilot":
        run(pilot_jobs(), out, int(sys.argv[3]) if len(sys.argv) > 3 else 2)
    table(out)
