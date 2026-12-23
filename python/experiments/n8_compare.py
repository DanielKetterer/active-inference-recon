"""N8's scored comparison: H8.1 to H8.6, the bet and the ordinary set
(hypotheses.md, "N8. Statistics" and "N8. Hypotheses").

    python -m experiments.n8_compare run 4       # every run, resumable, 4 processes
    python -m experiments.n8_compare status      # how many are done, nothing else
    python -m experiments.n8_compare score       # once, when every run is there

No peeking: `status` counts rows and `score` refuses an incomplete set.
"""

import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

from config import n8_config
from experiments.n8_pilot import mission_scenario
from sim.encounter import fly_member
from sim.mission import fly_mission
from sim.traffic import MissionTraffic
from tactical.agent import MODES

RES = os.path.join(os.path.dirname(__file__), "..", "..", "documentation", "results")
OUT = os.path.join(RES, "n8_compare.jsonl")
N_ENCOUNTER, N_ORDINARY, N_MISSION = 200, 100, 100          # rulings bn, bz
MARGIN = {"lost": 0.10, "targets": 0.25, "mission_lost": 0.10}
LINK_LEVEL = 0.975                       # two named link metrics share 5% (ruling cm)
B = 10_000


# ------------------------------------------------------------------ flying
def encounter_run(seed, mode, ordinary):
    r = fly_member(seed, mode, ordinary=ordinary)
    return dict(r, set="ordinary" if ordinary else "encounter")


def mission_run(seed, arm, max_time=8 * 3600.0):
    """One ablation mission; outcomes defined as in n5_sweep.run_one."""
    cfg = n8_config()
    sc = mission_scenario(seed, cfg)
    tr = MissionTraffic(sc, cfg, seed, link=arm == "link")
    r = fly_mission(sc, "full", seed, cfg, traffic=tr, max_time=max_time)
    probs = r["search_map"].cell_probs()
    conf = [(int(c), int(q)) for q, c in zip(*np.nonzero(probs >= cfg.mission.confirm_threshold))]
    truth = {tuple(int(v) for v in t) for t in sc.targets}
    return dict(set="mission", seed=seed, mode=arm, targets=len(r["true_targets_detected"]),
                confirmed_true=sum(c in truth for c in conf),
                confirmed_false=sum(c not in truth for c in conf), threat_dwell=r["threat_dwell"],
                fuel_margin=sc.fuel_budget * (1 - cfg.mission.fuel_reserve) - r["fuel_end"],
                failure=r["outcome"] != "returned" or r["threat_dwell"] > cfg.mission.threat_dwell_limit,
                met=tr.level.met, lost=len(tr.met_lost), engaged=float(np.mean([v[4] for v in tr.track])),
                refused=tr.refused)


def jobs():
    return [("encounter", s, m) for s in range(N_ENCOUNTER) for m in MODES] \
        + [("ordinary", s, m) for s in range(N_ORDINARY) for m in MODES] \
        + [("mission", s, a) for s in range(N_MISSION) for a in ("link", "cut")]


def do(job):
    kind, seed, mode = job
    return mission_run(seed, mode) if kind == "mission" else encounter_run(seed, mode, kind == "ordinary")


def rows(path=OUT):
    if not os.path.exists(path):
        return []
    with open(path) as fh:
        return [json.loads(line) for line in fh]


def run(procs=None):
    done = {(r["set"], r["seed"], r["mode"]) for r in rows()}
    todo = [j for j in jobs() if j not in done]
    print(f"{len(todo)} of {len(jobs())} runs to do", flush=True)
    with ProcessPoolExecutor(procs) as ex:
        for k, f in enumerate(as_completed([ex.submit(do, j) for j in todo]), 1):
            with open(OUT, "a") as fh:
                fh.write(json.dumps(f.result(), default=float) + "\n")
            if k % 25 == 0:
                print(f"{k} of {len(todo)}", flush=True)


# ------------------------------------------------------------------ scoring
def interval(d, strata=None, seed=0, level=0.95):
    """Mean of paired differences and its percentile-bootstrap interval, 95%
    unless told otherwise, seeds resampled within strata where given."""
    d, rng = np.asarray(d, float), np.random.default_rng(seed)
    strata = np.zeros(len(d), int) if strata is None else np.asarray(strata, int)
    bs = np.zeros(B)
    for g in np.unique(strata):
        v = d[strata == g]
        bs += v[rng.integers(0, len(v), (B, len(v)))].sum(1)
    lo, hi = np.percentile(bs / len(d), [50 * (1 - level), 50 * (1 + level)])
    return float(d.mean()), float(lo), float(hi)


def verdict(d, margin, strata=None, level=0.95):
    """The four verdicts, positive being the predicted direction."""
    m, lo, hi = interval(d, strata, level=level)
    out = dict(mean=m, lo=lo, hi=hi, n=len(d))
    if not np.any(d):
        bound = 1 - ((1 - level) / 2) ** (1 / len(d))
        return dict(out, bound=bound, verdict="null shown" if bound < margin else "inconclusive")
    if lo > 0:
        return dict(out, verdict="supported", small=bool(hi < margin))
    if hi < 0:
        return dict(out, verdict="opposite")
    return dict(out, verdict="null shown" if -margin < lo and hi < margin else "inconclusive")


def score(R):
    """Every number of the write-up, from the rows alone."""
    have = {(r["set"], r["seed"], r["mode"]) for r in R}
    missing = [j for j in jobs() if j not in have]
    if missing or len(R) != len(jobs()):
        raise SystemExit(f"not scored: {len(missing)} runs missing, {len(R) - len(have)} repeated")
    val = {(r["set"], r["seed"], r["mode"]): r for r in R}

    def diff(kind, a, b, key, seeds):
        return np.array([float(val[kind, s, a][key]) - float(val[kind, s, b][key]) for s in seeds])

    all_, half = list(range(N_ENCOUNTER)), np.arange(N_ENCOUNTER) % 2
    out = {"rates": {m: float(np.mean([val["encounter", s, m]["lost"] for s in all_])) for m in MODES}}

    def pair(name, worse, better, seeds, kind="encounter"):
        st = half[seeds] if kind == "encounter" else None
        v = verdict(diff(kind, worse, better, "lost", seeds), MARGIN["lost"], st)
        # no win without its price
        for key in ("deviation", "extra_fuel"):
            v[key] = interval(diff(kind, better, worse, key, seeds), st)
        v["bought"] = v["verdict"] == "supported" and (v["deviation"][1] > 0 or v["extra_fuel"][1] > 0)
        out[name] = v

    pair("H8.1", "rule", "full", all_)
    pair("H8.2", "mli", "full", all_)
    pair("H8.3", "mli", "no_info", all_)
    pair("H8.4", "no_info", "full", all_)
    # descriptive (ruling cl): split by the first intruder's label only
    for name, h in (("forced", 0), ("free", 1)):
        seeds = [s for s in all_ if s % 2 == h]
        for part, worse, better in (("information", "no_info", "full"), ("risk", "mli", "no_info")):
            out[f"descriptive: {part}, first intruder {name}"] = interval(diff("encounter", worse, better, "lost", seeds))
    out["spec: fewer losses than both baselines"] = all(out[k]["verdict"] == "supported" for k in ("H8.1", "H8.2"))
    info = diff("encounter", "no_info", "full", "lost", all_)
    risk = diff("encounter", "mli", "no_info", "lost", all_)
    m, lo, hi = interval(info - risk, half)
    out["bet"] = dict(mean=m, lo=lo, hi=hi, winner="Daniel (information)" if lo > 0
                      else "Claude (risk)" if hi < 0 else "nobody")
    ms = list(range(N_MISSION))
    # positive is the predicted direction: more targets, fewer losses with the link
    out["H8.6 targets"] = verdict(diff("mission", "link", "cut", "targets", ms), MARGIN["targets"], level=LINK_LEVEL)
    out["H8.6 losses"] = verdict(diff("mission", "cut", "link", "lost", ms), MARGIN["mission_lost"], level=LINK_LEVEL)
    two = {out["H8.6 targets"]["verdict"], out["H8.6 losses"]["verdict"]}
    out["spec: cutting the link worsens a named metric"] = "supported" in two
    out["H8.6 is a trade"] = {"supported", "opposite"} <= two
    out["H8.6 descriptive"] = {k: interval(diff("mission", "link", "cut", k, ms)) for k in
                               ("confirmed_true", "confirmed_false", "threat_dwell", "fuel_margin",
                                "failure", "met")}
    os_ = list(range(N_ORDINARY))
    out["ordinary"] = {"rates": {m: float(np.mean([val["ordinary", s, m]["lost"] for s in os_])) for m in MODES}}
    calm = [s for s in os_ if val["ordinary", s, "full"]["loss_share"] == 0]
    for m in MODES[1:]:
        out["ordinary"][f"{m} - full"] = {k: interval(diff("ordinary", m, "full", k, os_))
                                          for k in ("lost", "deviation", "extra_fuel")}
    out["ordinary"]["deviation where no intent would lose separation"] = \
        {m: float(np.mean([val["ordinary", s, m]["deviation"] for s in calm])) for m in MODES}
    for kind, seeds in (("encounter", all_), ("ordinary", os_)):
        out[f"{kind} spread"] = {m: {k: [float(np.median(v)), float(np.percentile(v, w))]
                                     for k, w in (("closest", 10), ("deviation", 90), ("extra_fuel", 90))
                                     for v in [[val[kind, s, m][k] for s in seeds]]} for m in MODES}
    return out


def main(what, procs=None):
    if what == "run":
        run(int(procs) if procs else None)
    elif what == "status":
        print(f"{len(rows())} of {len(jobs())} runs done")
    elif what == "score":
        out = score(rows())
        with open(os.path.join(RES, "n8_scores.json"), "w") as fh:
            json.dump(out, fh, indent=1)
        print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main(*sys.argv[1:])
