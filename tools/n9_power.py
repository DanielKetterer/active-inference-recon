"""N9: what the scored comparison can see. Simulates paired outcomes by seed; flies
nothing. Rates from the pilot (seeds 90000 to 90015). Run from python/.

    python ../tools/n9_power.py PILOT.jsonl
"""
import json
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, ".")
from experiments.n8_compare import verdict  # noqa: E402

CORE = (8.0, 10.0, 12.0)


def load(path):
    d = defaultdict(dict)
    for line in open(path, encoding="utf8"):
        r = json.loads(line)
        if r["kind"] == "conflict" and r["hazard"] and r["onset"] in CORE:
            d[r["seed"]].setdefault(r["onset"], {})[r["agent"]] = float(r["breach"])
    return d


def main(path, sims=400):
    d, rng = load(path), np.random.default_rng(0)
    for a, b, name in (("detect", "full", "H9.1 detection-only - full"), ("none", "full", "H9.7 no reflex - full")):
        x = np.array([np.mean([o[a] - o[b] for o in v.values()]) for v in d.values()])
        print(f"{name}: pilot {x.mean():+.3f}, sd by seed {x.std(ddof=1):.3f}, {len(x)} seeds")
        for shrink in (1.0, 0.5, 0.0):
            for n in (100, 150, 200):
                c = defaultdict(int)
                for _ in range(sims):
                    s = rng.choice(x - x.mean() * (1 - shrink), n)
                    m, half = s.mean(), 1.96 * s.std(ddof=1) / np.sqrt(n)
                    c["yes" if m > half else "opposite" if m < -half else "null" if abs(m) + half < 0.1 else "?"] += 1
                print(f"   if the true difference is {shrink:.0%} of that, {n} seeds: "
                      + ", ".join(f"{k} {v / sims:.0%}" for k, v in sorted(c.items())))


if __name__ == "__main__":
    main(sys.argv[1])
