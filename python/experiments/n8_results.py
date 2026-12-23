"""N8: the encounter and link results the page shows (H8.1 to H8.6,
documentation/hypotheses.md).

Reads documentation/results/n8_compare.jsonl (1,400 scored runs) and writes
web/replays/n8_results.json. Every number in the page's traffic results is a
field of that file, so web/check_replay.py can compare each one with it. The
scoring is experiments/n8_compare.score, unchanged; here its numbers are only
named, rounded and, for loss rates, put in percentage points.

    python -m experiments.n8_results
"""

import hashlib
import json
import os

import numpy as np

from experiments import n8_compare as C
from experiments import n8_scene as F
from experiments import n5_sweep as N5
from tactical.agent import MODES

DEST = os.path.join(os.path.dirname(__file__), "..", "..", "web", "replays", "n8_results.json")
BASE = N5.cell_key(20000.0, 20.0, 0.2)                 # the condition H8.6 flew (ruling ch)
PARTS = {"h1": "H8.1", "h2": "H8.2", "h3": "H8.3", "h4": "H8.4"}


def triple(v, scale=1.0, digits=4):
    m, lo, hi = (v["mean"], v["lo"], v["hi"]) if isinstance(v, dict) else v
    return {"mean": round(scale * m, digits), "lo": round(scale * lo, digits), "hi": round(scale * hi, digits)}


def build(path=C.OUT):
    raw = open(path, "rb").read()
    R = [json.loads(line) for line in raw.decode("utf8").splitlines() if line.strip()]
    S = C.score(R)

    def of(kind, mode, key):
        return [r[key] for r in R if r["set"] == kind and r["mode"] == mode]
    agents = {m: {"losses": int(sum(of("encounter", m, "lost"))),
                  "ordinary_losses": int(sum(of("ordinary", m, "lost"))),
                  "deviation": round(float(np.median(of("encounter", m, "deviation"))), 1),
                  "extra_fuel": round(float(np.median(of("encounter", m, "extra_fuel"))), 3)} for m in MODES}
    hyp = {k: dict(triple(S[h], 100.0, 2), verdict=S[h]["verdict"], deviation=triple(S[h]["deviation"], 1.0, 1),
                   extra_fuel=triple(S[h]["extra_fuel"], 1.0, 3), bought=S[h]["bought"]) for k, h in PARTS.items()}
    hyp["targets"] = dict(triple(S["H8.6 targets"]), verdict=S["H8.6 targets"]["verdict"])
    hyp["losses"] = dict(triple(S["H8.6 losses"]), verdict=S["H8.6 losses"]["verdict"])
    with open(F.OUT) as fh:
        held = [json.loads(line) for line in fh]
    # N5's flights of the same condition by the full agent, with no other traffic
    with open(N5.OUT) as fh:
        calm = [r for r in map(json.loads, fh) if r["cell"] == BASE and r["agent"] == "full"]
    empty = min(r["fuel_margin"] for r in R if r["set"] == "mission")        # the tank run dry
    return {"source": "documentation/results/n8_compare.jsonl",
            "source_sha256": hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest(),
            "interval": 0.95, "link_interval": C.LINK_LEVEL, "margin": round(100 * C.MARGIN["lost"], 1),
            "n_encounters": C.N_ENCOUNTER, "n_ordinary": C.N_ORDINARY, "n_missions": C.N_MISSION,
            "agents": agents, "hypotheses": hyp,
            "beats_both": S["spec: fewer losses than both baselines"],
            "link_helps": S["spec: cutting the link worsens a named metric"],
            "bet": dict(triple(S["bet"], 100.0, 2), winner=S["bet"]["winner"]),
            "missions": {**{a: dict({k: round(float(np.mean(of("mission", a, k))), 4) for k in ("targets", "lost", "met")},
                                    n=len(of("mission", a, "failure")), failures=int(sum(of("mission", a, "failure"))))
                            for a in ("link", "cut")},
                         # a failure with fuel left is one of time under threat
                         "failed_with_fuel": sum(r["failure"] and r["fuel_margin"] > empty + 0.1
                                                 for r in R if r["set"] == "mission")},
            "no_traffic": {"n": len(calm), "failures": int(sum(r["failure"] for r in calm))},
            "met_difference": triple(S["H8.6 descriptive"]["met"]),
            "held_in_view": {m: sum(r["held"] for r in held if r["mode"] == m) for m in MODES}}


if __name__ == "__main__":
    with open(DEST, "w", encoding="utf8", newline="\n") as fh:
        json.dump(build(), fh, indent=1)
        fh.write("\n")
