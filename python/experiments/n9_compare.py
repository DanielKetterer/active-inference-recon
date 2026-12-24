"""N9's scored comparison (hypotheses.md, "N9. Hypotheses"). Resumable; one JSON
line per event, holding every arm flown on it.

    python -m experiments.n9_compare run [workers]      # overnight on 4 processes
    python -m experiments.n9_compare score              # once, when run says complete
    python -m experiments.n9_compare time               # what is left, from the rows so far

Parts:  onset   hazards at six onsets, three agents (H9.1, H9.2, H9.6, H9.7)
        roc     hazards and passing traffic over the agents' whole ranges (H9.4, H9.8)
        shear   approaches with a cell and without (H9.3)
        tour    the downward link on and cut (H9.5)

A flight is not repeated where it cannot differ. If the full agent never engaged,
neither does detection-only (its triggers are among the full agent's) nor no
reflex, and the three are one flight. If the reflex never engaged at a sensitive
setting, it does not at a less sensitive one.
"""

import json
import math
import os
import sys
import time
from collections import defaultdict
from multiprocessing import Pool

import numpy as np

from config import Config
from experiments.n8_compare import interval, verdict
from reflex.controller import engage_level

RES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "documentation", "results")
OUT = os.path.join(RES, "n9_compare.jsonl")
ONSETS = (6.0, 8.0, 10.0, 12.0, 15.0, 20.0)
CORE = (8.0, 10.0, 12.0)                              # H9.1
SEEDS = dict(onset=150, roc=100, shear=100, tour=60)
LEVELS = (0.05, 0.1, 0.2, None, 0.6, 0.8, 0.9)        # engaging P; None: the default, 0.37
RANGES = (5000.0, 3000.0, 2000.0, None, 1000.0)  # detection-only's limit; None: 1,500 m
DETECTORS = ("react", "detect")                       # H9.4's baseline, and H9.8's: with the belief's veto
MARGIN = 0.10
LINK_MARGIN = 0.25                                    # per tour
LINK_LEVEL = 0.975
KEEP = ("breach", "nmac", "lost", "closest", "peak_p", "low_V", "deviation", "cost", "events", "wall",
        "low", "low_h", "lost_at", "fuel")


def slim(r):
    r = dict({k: r[k] for k in KEEP if k in r}, lost_at_all=r.get("lost_at") is not None)
    return dict(r, events=[[round(e["start"], 2), round(e["end"], 2), e["cause"], e["maneuver"], e["then"]]
                           for e in r["events"]])


def theta(level):
    c = Config().reflex
    return None if level is None else level / math.exp((c.pi_tactical - c.pi_0) / c.kappa)


def three(fly):
    """The three agents on one event, flying only what can differ."""
    full = fly("full")
    if not full["events"]:
        return dict(full=full, detect=full, none=full)
    detect = fly("detect")
    return dict(full=full, detect=detect, none=fly("none") if detect["events"] else detect)


def do(job):
    from sim.approach import fly_approach
    from sim.reflex_flight import fly_conflict
    from sim.tour import fly_tour
    from world.hazards import conflict_event, shear_event
    part, seed, x = job
    t0 = time.time()
    if part == "onset":
        e = conflict_event(seed, x, True)
        out = {k: slim(v) for k, v in three(lambda a: fly_conflict(e, a)).items()}
    elif part == "roc":
        e, out = conflict_event(seed, CORE[seed % 3], bool(x)), {}
        for agent, grid in (("full", LEVELS), ("detect", RANGES), ("react", RANGES)):
            quiet = None
            for g in grid:                                         # from the most sensitive setting
                if quiet is None:
                    f = fly_conflict(e, agent, theta=theta(g)) if agent == "full" else \
                        fly_conflict(e, agent, detect_range=g)
                    quiet = None if f["events"] else f
                out[f"{agent}/{g}"] = slim(quiet or f)
        out["none"] = slim(quiet or fly_conflict(e, "none"))
    elif part == "shear":
        e = shear_event(seed, bool(x))
        out = {k: slim(v) for k, v in three(lambda a: fly_approach(
            seed, a, strength=e.strength, radius=e.radius, core=e.core)).items()}
    else:
        from sim.tour import meetings
        flown = [{} for _ in meetings(seed)]
        out = {a: fly_tour(seed, a == "link", flown=flown) for a in ("cut", "link")}
    return dict(job=list(job), out=out, wall=round(time.time() - t0, 1))


def jobs(seeds=SEEDS, first=0):
    out = [("onset", first + s, o) for s in range(seeds["onset"]) for o in ONSETS]
    out += [("shear", first + s, x) for s in range(seeds["shear"]) for x in (1, 0)]
    out += [("roc", first + s, x) for s in range(seeds["roc"]) for x in (1, 0)]
    return out + [("tour", first + s, 0) for s in range(seeds["tour"])]


def rows(path=OUT):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf8") as fh:
        return [json.loads(line) for line in fh if line.endswith("\n")]


def mend(path):
    """Drop a last line cut off when a run was stopped, or the next one joins it."""
    if os.path.exists(path):
        with open(path, "rb+") as fh:
            data = fh.read()
            if data and not data.endswith(b"\n"):
                fh.truncate(data.rfind(b"\n") + 1)


def run(workers, path=OUT, todo=None):
    mend(path)
    done = {json.dumps(r["job"]) for r in rows(path)}
    todo = [j for j in (todo or jobs()) if json.dumps(list(j)) not in done]
    print(f"{len(todo)} events to go", flush=True)
    t0 = time.time()
    with Pool(workers) as pool, open(path, "a", encoding="utf8", newline="\n") as fh:
        for k, r in enumerate(pool.imap(do, todo), 1):
            fh.write(json.dumps(r, default=float) + "\n")
            fh.flush()
            if k % 25 == 0:
                print(f"{k} of {len(todo)}, {(time.time() - t0) / 3600:.1f} h", flush=True)
    print("complete", flush=True)


# ------------------------------------------------------------------- scoring
def curve(H, P, keys, none):
    """One agent's ROC as arrays (false activations, hazards escaped), sorted, with
    no reflex as its start and escapes never falling as sensitivity rises. H, P:
    {key: 0/1 array over events}: hazards let through, passing traffic reacted to."""
    pts = sorted([(0.0, 1.0 - none.mean())] + [(P[k].mean(), 1.0 - H[k].mean()) for k in keys])
    x, y = np.array(pts).T
    return x, np.maximum.accumulate(y)


def at(x, y, grid):
    """The curve read at false-activation rates `grid`: straight lines between
    settings (which a coin toss between them reaches), flat past the last."""
    ux = np.unique(x)
    uy = np.array([y[x == u].max() for u in ux])
    return np.interp(grid, ux, uy)


def roc_gap(H, P, none, base="react"):
    """Mean height of the full agent's curve above a detector's, over the false
    activation rates both reach."""
    full, det = [k for k in H if k.startswith("full")], [k for k in H if k.startswith(base)]
    a, b = curve(H, P, full, none), curve(H, P, det, none)
    top = min(a[0].max(), b[0].max())
    grid = np.linspace(0.0, top, 101)
    d = at(*a, grid) - at(*b, grid)
    return float(d.mean()), float((d >= -1e-12).mean()), float(top)


def cluster(R, part, pick, keep=lambda x: True):
    """Mean of pick(out) over each seed's events of one part, by seed."""
    d = defaultdict(list)
    for r in R:
        p, seed, x = r["job"]
        if p == part and keep(x):
            d[seed].append(pick(r["out"]))
    return np.array([np.mean(d[s]) for s in sorted(d)])


def score(R):
    b = lambda a, k="breach": lambda o: float(o[a][k])
    gap = lambda p, q, k="breach": lambda o: float(o[p][k]) - float(o[q][k])
    core, s = (lambda x: x in CORE), {}
    s["H9.1"] = verdict(cluster(R, "onset", gap("detect", "full"), core), MARGIN)
    s["H9.7"] = verdict(cluster(R, "onset", gap("none", "full"), core), MARGIN)
    by = {}
    for o in ONSETS:
        here = lambda x, o=o: x == o
        m, lo, hi = interval(cluster(R, "onset", gap("detect", "full"), here))
        by[o] = dict(mean=m, lo=lo, hi=hi, not_worse=bool(lo > -MARGIN),
                     through={a: float(cluster(R, "onset", b(a), here).mean()) for a in ("none", "detect", "full")})
    s["H9.2"] = dict(by=by, verdict="supported" if all(v["not_worse"] for v in by.values()) else
                     "opposite" if any(v["hi"] < 0 for v in by.values()) else "inconclusive")
    s["H9.3"] = verdict(cluster(R, "shear", gap("detect", "full", "lost_at_all"), lambda x: x == 1), MARGIN)
    s["shear"] = {a: float(cluster(R, "shear", b(a, "lost_at_all"), lambda x: x == 1).mean())
                  for a in ("none", "detect", "full")}
    s["shear"]["false"] = {a: float(cluster(R, "shear", lambda o, a=a: float(bool(o[a]["events"])),
                                            lambda x: x == 0).mean()) for a in ("detect", "full")}
    s["H9.4"], s["H9.8"] = (score_roc(R, base) for base in DETECTORS)
    tours = [r["out"] for r in R if r["job"][0] == "tour"]
    falses = lambda t: sum(m["activated"] and not m["hazard"] for m in t)
    through = lambda t: sum(m["through"] for m in t)
    s["H9.5"] = {name: verdict(np.array([f(t["cut"]) - f(t["link"]) for t in tours], float), LINK_MARGIN, level=LINK_LEVEL)
                 for name, f in (("false activations", falses), ("hazards let through", through))}
    s["tour"] = {a: dict(false=float(np.mean([falses(t[a]) for t in tours])),
                         through=float(np.mean([through(t[a]) for t in tours]))) for a in ("cut", "link")}
    ev = [r["out"]["full"]["events"] for r in R if r["job"][0] == "onset" or r["job"][0] == "shear" and r["job"][2]]
    gaps = [b[0] - a[1] for e in ev for a, b in zip(e, e[1:])]
    s["H9.6"] = dict(events=len(ev), more_than_once=sum(len(e) > 1 for e in ev), most=max(map(len, ev)),
                     shortest_gap=min(gaps, default=None),
                     verdict="supported" if all(len(e) < 2 for e in ev) else "opposite")
    F = [r["out"] for r in R if r["job"][0] == "onset" and r["job"][2] in CORE]
    s["spoiled"] = dict(events=len(F), saved=sum(o["none"]["breach"] and not o["full"]["breach"] for o in F),
                        spoiled=sum(o["full"]["breach"] and not o["none"]["breach"] for o in F),
                        slowest={a: min(o[a]["low_V"] for o in F) for a in ("none", "detect", "full")},
                        cost={a: float(np.mean([o[a]["cost"] for o in F])) for a in ("none", "detect", "full")})
    return s


def score_roc(R, base="react", n=2000):
    H, P = defaultdict(list), defaultdict(list)
    for r in sorted((r for r in R if r["job"][0] == "roc"), key=lambda r: r["job"][1]):
        for k, v in r["out"].items():
            (H if r["job"][2] else P)[k].append(float(v["breach"]) if r["job"][2] else float(bool(v["events"])))
    H, P = ({k: np.array(v) for k, v in d.items()} for d in (H, P))
    none = H.pop("none")
    P.pop("none")
    mean, share, top = roc_gap(H, P, none, base)
    rng, boot = np.random.default_rng(0), []
    for _ in range(n):
        i, j = rng.integers(0, len(none), len(none)), rng.integers(0, len(next(iter(P.values()))), len(next(iter(P.values()))))
        boot.append(roc_gap({k: v[i] for k, v in H.items()}, {k: v[j] for k, v in P.items()}, none[i], base)[0])
    lo, hi = np.percentile(boot, [2.5, 97.5])
    pts = {k: (float(P[k].mean()), float(1 - H[k].mean())) for k in H}
    return dict(mean=mean, lo=float(lo), hi=float(hi), above=share, reach=top, points=pts, none=float(1 - none.mean()),
                verdict="supported" if lo > 0 else "opposite" if hi < 0 else
                "null shown" if lo > -MARGIN and hi < MARGIN else "inconclusive")


def main(what, workers):
    if what == "run":
        run(workers)
    elif what == "time":
        R = rows()
        d = defaultdict(list)
        for r in R:
            d[r["job"][0]].append(r["wall"])
        guess = dict(onset=47.0, shear=17.0, roc=380.0, tour=630.0)              # trial flights, 2 busy cores
        left = sum(np.mean(d[p]) if d[p] else guess[p] for p, *_ in jobs()[len(R):])
        print({k: (len(v), round(float(np.mean(v)), 1)) for k, v in d.items() if v}, f"about {left / 3600 / workers:.1f} h left")
    else:
        R = rows()
        if len(R) < len(jobs()):
            sys.exit(f"{len(R)} of {len(jobs())} events: scored once, when complete")
        s = score(R)
        with open(os.path.join(RES, "n9_scores.json"), "w", encoding="utf8", newline="\n") as fh:
            json.dump(s, fh, indent=1)
        print(json.dumps(s, indent=1))


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 4)
