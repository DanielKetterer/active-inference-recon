"""N9: the reflex results the page shows (H9.1 to H9.8, documentation/hypotheses.md).

Reads documentation/results/n9_compare.jsonl (1,360 scored events) and writes
web/replays/n9_results.json. Every number in the page's reflex results is a field of
that file, so web/check_replay.py can compare each one with it. The scoring is
experiments/n9_compare.score, unchanged; here its numbers are only named, rounded
and, for rates, put in percentage points. `agents` holds the prices registered
beside H9.1 and H9.7, counted from the same rows.

    python -m experiments.n9_results
"""

import hashlib
import json
import os

import numpy as np

from experiments import n9_compare as C

DEST = os.path.join(os.path.dirname(__file__), "..", "..", "web", "replays", "n9_results.json")
AGENTS = ("full", "detect", "none")


def triple(v, scale=1.0, digits=4):
    return {k: round(scale * v[k], digits) for k in ("mean", "lo", "hi")}


def build(path=C.OUT):
    raw = open(path, "rb").read()
    R = [json.loads(line) for line in raw.decode("utf8").splitlines() if line.strip()]
    S = C.score(R)
    core = [r["out"] for r in R if r["job"][0] == "onset" and r["job"][2] in C.CORE]
    cells = [r["out"] for r in R if r["job"][0] == "shear" and r["job"][2]]
    calm = [r["out"] for r in R if r["job"][0] == "shear" and not r["job"][2]]
    fuel = {a: float(np.mean([o[a]["fuel"] for o in core])) for a in AGENTS}
    agents = {a: {"margin_lost": int(sum(o[a]["lost_at_all"] for o in cells)),
                  "calm_escapes": int(sum(bool(o[a]["events"]) for o in calm)),
                  "breaches": int(sum(o[a]["breach"] for o in core)),
                  "dodges": int(sum(bool(o[a]["events"]) for o in core)),
                  "deviation": round(float(np.mean([o[a]["deviation"] for o in core])), 1),
                  "fuel_more": round(fuel[a] / fuel["none"] - 1.0, 4),
                  "nmac": int(sum(o[a]["nmac"] for o in core)),
                  "prevented": int(sum(o["none"]["breach"] and not o[a]["breach"] for o in core)),
                  "caused": int(sum(o[a]["breach"] and not o["none"]["breach"] for o in core))} for a in AGENTS}
    by = S["H9.2"]["by"]
    onsets = [dict(onset=o, let_in={a: round(by[o]["through"][a], 4) for a in AGENTS},
                   **triple(by[o], 100.0, 2)) for o in C.ONSETS]
    hyp = {k: dict(triple(S[h], 100.0, 2), verdict=S[h]["verdict"])
           for k, h in (("h1", "H9.1"), ("h3", "H9.3"), ("h4", "H9.4"), ("h7", "H9.7"), ("h8", "H9.8"))}
    hyp["h2"] = {"verdict": S["H9.2"]["verdict"], "worst_lo": min(v["lo"] for v in onsets)}
    for k, name in (("false", "false activations"), ("through", "hazards let through")):
        hyp[k] = dict(triple(S["H9.5"][name]), verdict=S["H9.5"][name]["verdict"])
    hyp["h6"] = {"verdict": S["H9.6"]["verdict"], "events": S["H9.6"]["events"], "twice": S["H9.6"]["more_than_once"]}
    points = S["H9.4"]["points"]
    react = {k: v for k, v in points.items() if k.startswith("react")}
    best = max(react.values(), key=lambda v: (v[1], -v[0]))
    top = max((v for k, v in points.items() if k.startswith("full")), key=lambda v: (v[1], -v[0]))
    return {"source": "documentation/results/n9_compare.jsonl",
            "source_sha256": hashlib.sha256(raw.replace(b"\r\n", b"\n")).hexdigest(),
            "interval": 0.95, "link_interval": C.LINK_LEVEL, "margin": round(100 * C.MARGIN, 1), "link_margin": C.LINK_MARGIN,
            "n_events": len(R), "n_traffic": len(core), "n_cells": len(cells), "n_calm": len(calm),
            "n_tours": C.SEEDS["tour"], "core": [min(C.CORE), max(C.CORE)],
            "agents": agents, "onsets": onsets, "hypotheses": hyp,
            # the spec's onset test needs both halves
            "onset_test": S["H9.1"]["verdict"] == S["H9.2"]["verdict"] == "supported",
            "roc": {"reach": S["H9.4"]["reach"], "react_least_false": min(v[0] for v in react.values()),
                    "react_best": {"false": best[0], "cleared": best[1]}, "full_best": {"false": top[0], "cleared": top[1]}}}


if __name__ == "__main__":
    with open(DEST, "w", encoding="utf8", newline="\n") as fh:
        json.dump(build(), fh, indent=1)
        fh.write("\n")
