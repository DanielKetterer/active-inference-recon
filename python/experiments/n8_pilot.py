"""N8 pilot: gates and run times, on seeds that are never scored (1000 and up).

    python -m experiments.n8_pilot encounters    # gate bp: the two baselines' losses
    python -m experiments.n8_pilot missions      # gate ch: does the link change a choice?
    python -m experiments.n8_pilot timing        # seconds per scored run, all agents
    python -m experiments.n8_pilot report

Rulings bp and ch say what the pilot may see. The full and no-information
agents' separation losses and every mission outcome are neither printed nor
written: `timing` flies them and keeps the clock alone.
"""

import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

from config import Config
from mission.planner import G_of, habit_prior, select
from sim.encounter import fly_member
from sim.mission import fly_mission
from sim.traffic import MissionTraffic
from tactical.link import TrafficBelief
from world.scenario import generate_crossing

OUT = os.path.join(os.path.dirname(__file__), "..", "..", "documentation", "results", "n8_pilot.jsonl")
BASELINES = ("rule", "mli")


def mission_scenario(seed, cfg):
    """N5's base cell (ruling ch)."""
    sw = cfg.sweep
    return generate_crossing(seed, cfg, across=sw.base_zone, wind_speed=sw.base_wind,
                             flow_dropout=sw.base_dropout)


def encounter_job(seed, mode):
    r = fly_member(seed, mode)
    return dict(kind="encounter", seed=seed, mode=mode, lost=bool(r["lost"]), forced=r["forced"],
                warning=Config().encounters.first_loss_min, wall=r["wall"])


def mission_job(seed):
    """One linked mission. At each decision the same belief is also scored with
    the prior's charge, before the real decision and without touching it."""
    cfg = Config()
    sc = mission_scenario(seed, cfg)
    tr = MissionTraffic(sc, cfg, seed, link=True)
    flips, prior, t0 = [], TrafficBelief(sc.area, cfg), time.time()
    start = tr.start

    def attach(agent, s):
        out = start(agent, s)
        real = agent.plan

        def plan():
            agent.ekf.predict_to(agent.t)
            x, y, psi = agent.view()
            learned, tail = agent.planner.traffic, agent.tail
            agent.planner.traffic = prior
            r = agent.planner.evaluate(agent.ekf.m, agent.ekf.P, x, y, psi, agent.phi_est,
                                       agent.fuel, agent.t)
            agent.planner.traffic = learned
            _, marg = select(r["plans"], G_of(r["terms"], agent.mode), cfg.mission.gamma,
                             habit_prior(r["plans"], tail, cfg.mission.commit_bonus))
            rec = real()
            flips.append((tr.level.met, int(np.argmax(marg)) != rec["picks"][agent.mode]))
            return rec

        agent.plan = plan
        return out

    tr.start = attach
    r = fly_mission(sc, "full", seed, cfg, traffic=tr)
    return dict(kind="mission", seed=seed, met=tr.level.met, arrivals=len(tr.field.arrivals),
                engagements=len(tr.level.log), decisions=len(flips),
                flips=sum(f for _, f in flips), flips_after_meeting=sum(f for n, f in flips if n > 0),
                minutes=r["t_end"] / 60.0, rate_busy=cfg.encounters.rate_busy,
                rate_quiet=cfg.encounters.rate_quiet, wall=time.time() - t0)


def timing_job(seed, mode):
    if mode in ("link", "cut"):
        cfg = Config()
        sc, t0 = mission_scenario(seed, cfg), time.time()
        fly_mission(sc, "full", seed, cfg, traffic=MissionTraffic(sc, cfg, seed, link=mode == "link"))
        wall = time.time() - t0
    else:
        wall = fly_member(seed, mode)["wall"]
    return dict(kind="timing", seed=seed, mode=mode, wall=wall)


def rows():
    if not os.path.exists(OUT):
        return []
    with open(OUT) as fh:
        return [json.loads(line) for line in fh]


def run(jobs, procs):
    """Resumable: finished jobs are appended as they land."""
    cfg = Config().encounters
    # rows remember the setting they were flown with; a changed setting reruns
    now = {"mission": cfg.rate_busy, "encounter": cfg.first_loss_min}
    done = {(r["kind"], r["seed"], r.get("mode"), r.get("rate_busy", r.get("warning"))) for r in rows()}
    jobs = [j for j in jobs if (j[1], j[2][0], j[2][1] if len(j[2]) > 1 else None,
                                now.get(j[1])) not in done]
    with ProcessPoolExecutor(procs) as ex:
        for f in as_completed([ex.submit(fn, *a) for fn, _, a in jobs]):
            with open(OUT, "a") as fh:
                fh.write(json.dumps(f.result(), default=float) + "\n")


def report():
    R = rows()
    for warn, m in sorted({(r["warning"], r["mode"]) for r in R if r["kind"] == "encounter"}, reverse=True):
        e = [r for r in R if r["kind"] == "encounter" and r["mode"] == m and r["warning"] == warn]
        if e:
            half = {f: np.mean([r["lost"] for r in e if r["forced"] == f]) for f in (True, False)}
            print(f"{warn:g} s warning, {m}: loses separation in {np.mean([r['lost'] for r in e]):.0%} of {len(e)} pilot "
                  f"encounters (forced {half[True]:.0%}, free {half[False]:.0%}); gate: at least 10%")
    for busy in sorted({r["rate_busy"] for r in R if r["kind"] == "mission"}):
        m = [r for r in R if r["kind"] == "mission" and r["rate_busy"] == busy]
        met = np.array([r["met"] for r in m])
        print(f"missions, {busy:g} per hour in busy regions: {len(m)}; intruders met: median "
              f"{np.median(met):g}, range {met.min()} to {met.max()}, none in {np.sum(met == 0)}; "
              f"{np.mean([r['minutes'] for r in m]):.0f} minutes each\n  the link changed the top choice after "
              f"a meeting in {np.mean([r['flips_after_meeting'] > 0 for r in m]):.0%} of missions "
              f"(gate: at least 50%), {np.sum([r['flips_after_meeting'] for r in m])} decisions of "
              f"{np.sum([r['decisions'] for r in m])}")
    t = {}
    for r in R:
        if r["kind"] == "timing":
            t.setdefault(r["mode"], []).append(r["wall"])
    if t:
        s = {k: np.mean(v) for k, v in t.items()}
        print("seconds per run: " + ", ".join(f"{k} {v:.0f}" for k, v in s.items()))
        enc = sum(s.get(k, 0) for k in ("full", "no_info", "mli", "rule"))
        total = 300 * enc + 100 * (s.get("link", 0) + s.get("cut", 0))
        print(f"scored runs: {total / 3600:.1f} core-hours")


def main(what, n=None, procs=None):
    if what == "encounters":
        run([(encounter_job, "encounter", (s, m)) for s in range(1000, 1000 + (n or 50)) for m in BASELINES], procs)
    elif what == "missions":
        run([(mission_job, "mission", (s,)) for s in range(1000, 1000 + (n or 20))], procs)
    elif what == "timing":
        run([(timing_job, "timing", (s, m)) for s in range(1000, 1000 + (n or 4))
             for m in ("full", "no_info", "mli", "rule", "link", "cut")], procs)
    report()


if __name__ == "__main__":
    main(sys.argv[1], *(int(v) for v in sys.argv[2:]))
