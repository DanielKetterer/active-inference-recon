"""Fly one sweep seed again with all four agents and draw them side by side.

Missions are deterministic by seed given the same code and machine, so a
seed from n5_sweep_h59.jsonl can be re-flown exactly. The re-flight is
checked against the sweep's record (end time, fuel, targets, dwell): if
they disagree, the figure is labelled as not matching the sweep.

Run from python/:
    python -m experiments.n5_compare z20_w25_d0.2 7
    python -m experiments.n5_compare z20_w25_d0.2 7 --procs 4
    python -m experiments.n5_compare custom:hard_corner 0   (experiments/n5_scenarios.py)
Writes out/n5_compare/<cell>_seed<k>/compare.png and one trace .npz per
agent (true and believed tracks, covariance, fuel, decisions).

Re-fly on the machine that ran the sweep: -march=native code on another
CPU can round differently, and a long mission amplifies the difference.
"""

import argparse
import json
import math
import os
import re
from multiprocessing import Pool

import numpy as np

from config import release1_config
from experiments.n5_sweep import AGENTS, OUT, _load
from mission.guidance import NAMES, SWEEP
from mission.lawnmower import LawnmowerAgent
from sim.mission import fly_mission
from world.scenario import generate_crossing

HERE = os.path.dirname(os.path.abspath(__file__))
FIG_ROOT = os.path.join(HERE, "..", "out", "n5_compare")
COLORS = {"full": "#1f6fb4", "goal_only": "#2a9d5c", "ce": "#d1495b", "lawnmower": "#7a7a7a"}
LABELS = {"full": "Full", "goal_only": "Goal-only", "ce": "CE", "lawnmower": "Lawnmower"}


def make_scenario(cell, seed, cfg):
    """A sweep cell name (z20_w25_d0.2) or custom:<builder> from n5_scenarios."""
    if cell.startswith("custom:"):
        from experiments.n5_scenarios import SCENARIOS
        return SCENARIOS[cell.split(":", 1)[1]](seed, cfg)
    zone, wind, dropout = parse_cell(cell)
    return generate_crossing(seed, cfg, across=zone, wind_speed=wind, flow_dropout=dropout)


def parse_cell(cell):
    m = re.fullmatch(r"z([\d.]+)_w([\d.]+)_d([\d.]+)", cell)
    if not m:
        raise SystemExit(f"cell should look like z20_w25_d0.2, got {cell!r}")
    return float(m.group(1)) * 1000.0, float(m.group(2)), float(m.group(3))


def fly(args):
    agent_name, seed, cell, outdir = args
    cfg = release1_config()
    sc = make_scenario(cell, seed, cfg)
    max_time = 3 * cfg.sweep.mission_minutes * 60
    if agent_name == "lawnmower":
        out = fly_mission(sc, cfg=cfg, seed=seed, agent=LawnmowerAgent(sc.known(), cfg),
                          max_time=max_time)
    else:
        out = fly_mission(sc, mode=agent_name, seed=seed, cfg=cfg, decide="sample",
                          max_time=max_time)
    dec = out["decisions"]
    np.savez_compressed(
        os.path.join(outdir, f"{agent_name}.npz"),
        t=out["t"], x=out["x"], y=out["y"], m=out["m"][:, :2], P=out["P"][:, :2, :2],
        fuel=out["fuel"], gps_up=out["gps_up"], in_threat=out["in_threat"], prim=out["prim"],
        dec_t=np.array([d["t"] for d in dec]), dec_x=np.array([d["x"] for d in dec]),
        dec_y=np.array([d["y"] for d in dec]), dec_action=np.array([d["action"] for d in dec]),
        detected=np.array(out["true_targets_detected"], dtype=int))
    zp = sc.zones.jammed[0]
    return {"agent": agent_name, "outcome": out["outcome"], "t_end": float(out["t_end"]),
            "fuel_used": float(out["fuel_end"]), "threat_dwell": float(out["threat_dwell"]),
            "targets_detected": len(out["true_targets_detected"]),
            "zone_share": float(np.mean([zp.contains(a, b) for a, b in zip(out["x"], out["y"])])),
            "fuel_margin": float(sc.fuel_budget * (1 - cfg.mission.fuel_reserve) - out["fuel_end"])}


def check(flown, recs, cell, seed):
    """Compare each re-flight with the sweep's record for this cell and seed."""
    lines, ok = [], True
    for f in flown:
        r = next((r for r in recs if r["cell"] == cell and r["seed"] == seed
                  and r["agent"] == f["agent"] and "fuel_used" in r), None)
        if r is None:
            lines.append(f"{f['agent']}: no sweep record to check against")
            continue
        same = (abs(r["t_end"] - f["t_end"]) < 1e-6 and abs(r["fuel_used"] - f["fuel_used"]) < 1e-6
                and r["targets_detected"] == f["targets_detected"]
                and abs(r["threat_dwell"] - f["threat_dwell"]) < 1e-6)
        ok &= same
        lines.append(f"{f['agent']}: {'matches the sweep' if same else 'DOES NOT match the sweep'}")
    return ok, lines


def _ellipse(mean, P, k=2.4477):
    vals, vecs = np.linalg.eigh(0.5 * (P + P.T))
    vals = np.clip(vals, 0, None)
    a = np.linspace(0, 2 * np.pi, 60)
    circ = np.stack([np.cos(a), np.sin(a)])
    return (vecs @ (k * np.sqrt(vals)[:, None] * circ)).T + mean


def draw(cell, seed, flown, outdir, matched):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    cfg = release1_config()
    sc = make_scenario(cell, seed, cfg)
    A, cell_m = sc.area / 1000.0, sc.cell / 1000.0
    summ = {f["agent"]: f for f in flown}
    fig = plt.figure(figsize=(13, 15))
    gs = fig.add_gridspec(3, 2, height_ratios=[1, 1, 0.55], hspace=0.28, wspace=0.12)
    for i, a in enumerate(AGENTS):
        ax = fig.add_subplot(gs[i // 2, i % 2])
        d = np.load(os.path.join(outdir, f"{a}.npz"))
        ax.imshow(sc.intel_prior, origin="lower", extent=[0, A, 0, A], cmap="Oranges",
                  alpha=0.55, interpolation="nearest")
        for z in sc.zones.jammed:
            ax.add_patch(Polygon(z.vertices / 1000.0, closed=True, fc="#9ecae1", ec="#3182bd",
                                 alpha=0.35, hatch="//", lw=1.2))
        for th in sc.zones.threats:
            ax.add_patch(Circle(th.center / 1000.0, th.radius / 1000.0, fc="#e34a33",
                                ec="#b30000", alpha=0.25, lw=1))
        for lm in sc.zones.landmarks:
            ax.plot(*(lm.position / 1000.0), marker="^", color="k", ms=7, ls="")
        ax.plot(*(sc.base / 1000.0), marker="*", color="k", ms=14, ls="")
        sw = d["dec_action"] == SWEEP
        for x, y in zip(d["dec_x"][sw], d["dec_y"][sw]):
            c, r = int(x // sc.cell), int(y // sc.cell)
            ax.add_patch(Rectangle((c * cell_m, r * cell_m), cell_m, cell_m, fc=COLORS[a],
                                   ec=COLORS[a], lw=1.2, alpha=0.25, zorder=3))
        x, y, m = d["x"] / 1000.0, d["y"] / 1000.0, d["m"] / 1000.0
        ax.plot(x, y, color=COLORS[a], lw=1.6, label="true track")
        ax.plot(m[:, 0], m[:, 1], color="k", lw=0.8, ls="--", alpha=0.7, label="believed")
        for j in range(0, len(x), 300):            # 95% position ellipse every 5 min
            e = _ellipse(d["m"][j], d["P"][j]) / 1000.0
            ax.plot(e[:, 0], e[:, 1], color="k", lw=0.6, alpha=0.6)
        det = set(int(v) for v in d["detected"])
        for ti, p in enumerate(sc.target_positions / 1000.0):
            if ti in det:
                ax.plot(*p, marker="o", ms=8, mfc="#2ca02c", mec="k", ls="")
            else:
                ax.plot(*p, marker="x", ms=8, mew=2, color="#7f0000", ls="")
        s = summ[a]
        ax.set_title(f"{LABELS[a]}: {s['outcome']}, targets {s['targets_detected']}/"
                     f"{len(sc.target_positions)}, dwell {s['threat_dwell']:.0f} s,\n"
                     f"fuel margin {s['fuel_margin']:.1f} kg, time in zone {s['zone_share']:.0%}, "
                     f"{s['t_end'] / 60:.0f} min", fontsize=10)
        ax.set_xlim(0, A)
        ax.set_ylim(0, A)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=8)
        if i == 0:
            ax.legend(loc="upper right", fontsize=8)
    ax1 = fig.add_subplot(gs[2, 0])
    ax2 = fig.add_subplot(gs[2, 1])
    for a in AGENTS:
        d = np.load(os.path.join(outdir, f"{a}.npz"))
        t = d["t"] / 60.0
        err = np.hypot(d["x"] - d["m"][:, 0], d["y"] - d["m"][:, 1])
        sd = np.sqrt(np.clip(d["P"][:, 0, 0] + d["P"][:, 1, 1], 0, None))
        ax1.plot(t, err, color=COLORS[a], lw=1.2, label=f"{LABELS[a]} error")
        ax1.plot(t, sd, color=COLORS[a], lw=0.8, ls=":", alpha=0.9)
        ax2.plot(t, d["fuel"], color=COLORS[a], lw=1.4, label=LABELS[a])
    ax1.set_xlabel("minutes")
    ax1.set_ylabel("position error, m (dotted: believed 1-sigma)")
    ax1.legend(fontsize=8)
    ax2.axhline(sc.fuel_budget, color="k", lw=1)
    ax2.axhline(sc.fuel_budget * (1 - cfg.mission.fuel_reserve), color="k", lw=1, ls="--")
    ax2.set_xlabel("minutes")
    ax2.set_ylabel("fuel burned, kg (solid: tank, dashed: reserve line)")
    ax2.legend(fontsize=8)
    tag = "" if matched else "  [re-flight does NOT match the sweep record]"
    wind = float(np.hypot(*sc.wind_steady))
    zone_km = sc.zones.jammed[0].across / 1000.0
    dropout = cfg.sensors.flow_dropout if sc.flow_dropout is None else sc.flow_dropout
    zone_txt = "" if cell.startswith("custom:") else f"zone {zone_km:.0f} km, "
    fig.suptitle(f"{cell}, seed {seed}: {zone_txt}wind {wind:g} m/s, "
                 f"flow dropout {dropout:.0%}{tag}\nshaded: intel prior; hatched: jammed zone; "
                 f"red: threats; triangles: landmarks; star: base; green dots: targets found, "
                 f"dark x: missed; squares: cells swept", fontsize=11)
    path = os.path.join(outdir, "compare.png")
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cell")
    ap.add_argument("seed", type=int)
    ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--results", default=OUT, help="sweep JSONL to check the re-flight against")
    a = ap.parse_args()
    outdir = os.path.join(FIG_ROOT, f"{a.cell.replace(':', '_')}_seed{a.seed}")
    os.makedirs(outdir, exist_ok=True)
    jobs = [(ag, a.seed, a.cell, outdir) for ag in AGENTS]
    with Pool(min(a.procs, len(jobs))) as pool:
        flown = pool.map(fly, jobs)
    ok, lines = check(flown, _load(a.results), a.cell, a.seed)
    for line in lines:
        print(line)
    with open(os.path.join(outdir, "summary.json"), "w") as fh:
        json.dump({"cell": a.cell, "seed": a.seed, "matches_sweep": ok, "agents": flown}, fh, indent=1)
    print("figure:", draw(a.cell, a.seed, flown, outdir, ok))


if __name__ == "__main__":
    main()
