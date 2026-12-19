"""Build a self-contained browser replay from the archived N4/N5 results."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / "documentation/results"
DEFAULT = ROOT / "python/out/n6/index.html"
AGENTS = ("full", "goal_only", "ce", "lawnmower")
SCENES = {
    "n4_scenes": ("H4.1", "H4.2", "H4.3", "H4.4_full", "H4.4_ce", "H4.5", "H4.6"),
    "n5_scenes": ("drift_full", "drift_ce", "mirror_full", "mirror_ce"),
}


def records(directory, name, key, cases, count):
    """Enforce complete pairs even when the runner wrote runs out of order."""
    expected = {(case, seed) for case in cases for seed in range(count)}
    found = {}
    with (directory / (name + ".jsonl")).open(encoding="utf8") as f:
        for line in f:
            row = json.loads(line)
            idx = row[key], row["seed"]
            if idx not in expected or idx in found:
                raise ValueError(f"{name} unexpected or duplicate run {idx}")
            found[idx] = row
    if expected - found.keys():
        raise ValueError(f"{name} missing runs {sorted(expected - found.keys())}")
    return [found[k] for k in sorted(found)]


def sweep_frames(sweeps):
    """Compare adjacent logged sweeps, regardless of intervening other actions."""
    seen = Counter()
    previous = None
    frames = []
    for xy in sweeps:
        x, y = xy
        if not all(type(v) is int and 0 <= v < 20 for v in xy):
            raise ValueError(f"Invalid grid cell {xy}")
        cell = (x, y)
        kind = "new" if not seen[cell] else "same" if previous == cell else "back"
        seen[cell] += 1
        frames.append(dict(x=x, y=y, kind=kind, visits=seen[cell]))
        previous = cell
    return frames


def archive(directory=RESULTS):
    grid = {a: [] for a in AGENTS}
    for r in records(directory, "n5_grid_h58", "agent", AGENTS, 20):
        a = r["agent"]
        if bool(r["sweeps"]) != (a != "lawnmower"):
            raise ValueError(f"Unexpected sweep log for {a}")
        if not 0 <= r["targets_detected"] <= r["n_targets"]:
            raise ValueError("Detection count outside scenario total")
        frames = sweep_frames(r["sweeps"])
        counts = Counter(f["kind"] for f in frames)
        grid[a].append(dict(seed=r["seed"], detected=r["targets_detected"],
                            available=r["n_targets"], outcome=r["outcome"],
                            dwell=r["threat_dwell"], frames=frames,
                            same=counts["same"], back=counts["back"]))
    for rows in zip(*grid.values()):
        if len({(r["available"], r["seed"]) for r in rows}) != 1:
            raise ValueError("Mismatched scenarios")
    scenes = {}
    for name, cases in SCENES.items():
        for r in records(directory, name, "case", cases, 10):
            ds = r["decisions"]
            if not ds or any(b["t"] <= a["t"] for a, b in zip(ds, ds[1:])):
                raise ValueError("Missing or unordered decisions")
            for d in ds:
                if not (d["action"] in range(13) and 0 <= d["p"] <= 1+1e-12
                        and 0 <= d["sigma"] and 0 <= d["t"] <= r["t_end"]+1e-6):
                    raise ValueError("Invalid decision")
            scenes.setdefault(r["case"], []).append(dict(
                seed=r["seed"], mode=r["mode"], fixture=r["scenario"],
                sampled=name == "n5_scenes", frames=ds))
    stats = {}
    for a, rows in grid.items():
        stats[a] = dict(detected=sum(r["detected"] for r in rows),
                        dwell=math.fsum(r["dwell"] for r in rows),
                        sweeps=sum(len(r["frames"]) for r in rows),
                        same=sum(r["same"] for r in rows), back=sum(r["back"] for r in rows))
    paired = [f["detected"]-g["detected"] for f, g in zip(grid["full"], grid["goal_only"])]
    return dict(grid=grid, scenes=scenes, stats=stats, paired=paired,
                available=sum(r["available"] for r in grid["full"]))


def teaching_runs():
    traces = {}
    for name in ("denied_launch_3", "calibrate_edge"):
        for mode in ("full", "full_early", "goal_only", "ce"):
            key = f"{name}_{mode}"
            run = json.loads((ROOT / "web/traces" / (key + ".json")).read_text())
            f = run["frames"]
            if (run["fixture"], run["mode"], run["seed"]) != (name, mode, 0):
                raise ValueError(f"Incorrect trace identity {key}")
            if f["t"] != list(range(len(f["t"]))) or any(len(v) != len(f["t"]) for v in f.values()):
                raise ValueError(f"Expected aligned one-second samples in {key}")
            traces[key] = run
    return traces


def game_data():
    root = ROOT / "web/play-data"
    world = json.loads((root / "world.json").read_text())
    # The browser reconstructs agent tracks from committed actions and the shared tape.
    for name, sc in world["scenes"].items():
        sc["runs"] = {}
        for mode in ("full", "full_early", "goal_only", "ce"):
            record = json.loads((root / f"{name}-{mode}.json").read_text())
            if record["name"] != name or record["mode"] != mode or record["commands"][:8] != [2]*8:
                raise ValueError(f"Incorrect play record for {name} {mode}")
            sc["runs"][mode] = record["commands"][8:]
    return json.dumps(world, separators=(",", ":"), allow_nan=False).replace("<", r"\u003c")


def build(dest=DEFAULT):
    source = (ROOT / "web/replay.html").read_text(encoding="utf8")
    for marker, filename in (("__LAB_HTML__", "lab.html"), ("__LAB_CSS__", "lab.css"),
                             ("__FLIGHT_JS__", "flight.js"), ("__PLAY_HTML__", "play.html"),
                             ("__PLAY_CSS__", "play.css"), ("__PLAY_MODEL__", "play-model.js"),
                             ("__PLAY_UI__", "play.js"), ("__COST_HTML__", "cost.html"),
                             ("__COST_CSS__", "cost.css"), ("__COST_JS__", "cost.js"),
                             ("__RECORDINGS_JS__", "recordings.js"), ("__POLICY_JS__", "policy.js")):
        source = source.replace(marker, (ROOT / "web" / filename).read_text(encoding="utf8"))
    source = source.replace("__GAME_DATA__", game_data())
    for name in ("decisions", "sensitivity", "information"):
        data = json.loads((ROOT / "web/play-data" / f"{name}.json").read_text())
        payload = json.dumps(data, separators=(",", ":"), allow_nan=False)
        source = source.replace(f"__{name.upper()}__", payload.replace("<", r"\u003c"))
    traces = json.dumps(teaching_runs(), separators=(",", ":"), allow_nan=False)
    source = source.replace("__TRACES__", traces.replace("<", r"\u003c"))
    payload = json.dumps(archive(), separators=(",", ":"), allow_nan=False).replace("<", r"\u003c")
    if source.count("__ARCHIVE__") != 1:
        raise ValueError("Expected exactly one data placeholder")
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(source.replace("__ARCHIVE__", payload), encoding="utf8")
    return dest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    print(build(parser.parse_args().output))
