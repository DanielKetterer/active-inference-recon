"""N4 demo: the mission agent flies `calibrate_edge_noflow` for an hour.

Every decision is the mode of the action marginal from the full expected
free energy. The figure shows:
  (a) the map: true and believed tracks coloured by primitive, decisions
      marked, zones, threats, landmarks and the intel prior;
  (b) uncertainty over time: position sigma and the calibration sigmas,
      with GPS availability shaded;
  (c) the chosen plan's G terms at every decision (stacked, nats);
  (d) what goal-only and certainty-equivalent would have picked from the
      same evaluations, and the decision time.

Run:  python -m demos.demo_n4      (writes documentation/figures/n4_demo.png)
"""

import math
import os
import time

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon

from config import release1_config
from mission.guidance import SHORT, NAMES, ORBIT, LANDMARK, EXIT, SWEEP, RETURN
from mission.planner import TERMS
from sim.mission import fly_mission
from world.scenario import fixture

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "..", "documentation", "figures", "n4_demo.png")

PRIM_COLOR = {**{k: "#7f8c8d" for k in range(8)}, SWEEP: "#2e86de", ORBIT: "#e67e22",
              LANDMARK: "#27ae60", EXIT: "#8e44ad", RETURN: "#c0392b", -1: "#7f8c8d"}
TERM_COLOR = {"ig_nav": "#e67e22", "ig_search": "#2e86de", "u_confirm": "#1abc9c", "u_detect": "#f1c40f",
              "v_togo": "#95a5a6", "c_threat": "#c0392b", "c_fuel": "#8e44ad",
              "c_shadow": "#16a085", "c_timely": "#d35400", "c_forfeit": "#8e44ad", "c_time": "#34495e"}


def run(seed=0, minutes=60):
    sc = fixture("calibrate_edge_noflow")
    t0 = time.time()
    out = fly_mission(sc, mode="full", seed=seed, decide="mode", max_time=minutes * 60)
    out["wall"] = time.time() - t0
    return out


def figure(out, path=FIG):
    sc = out["scenario"]
    cfg = release1_config()
    decs = out["decisions"]
    fig = plt.figure(figsize=(15, 10.5))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.05, 1], height_ratios=[1, 1, 0.55],
                          hspace=0.42, wspace=0.18)

    # (a) map
    ax = fig.add_subplot(gs[:2, 0])
    n, cell = 20, sc.cell
    ax.imshow(sc.intel_prior, origin="lower", extent=(0, 60, 0, 60), cmap="Greys",
              vmin=0, vmax=0.8, alpha=0.55)
    for z in sc.zones.jammed:
        ax.add_patch(Polygon(z.vertices / 1e3, closed=True, fc="#f9e79f", ec="#b7950b",
                             alpha=0.45, lw=1.2, label="GPS jammed"))
    for z in sc.zones.threats:
        ax.add_patch(Circle(z.center / 1e3, z.radius / 1e3, fc="#f5b7b1", ec="#c0392b",
                            alpha=0.5, lw=1.2, label="threat zone"))
    for lm in sc.zones.landmarks:
        ax.plot(*(lm.position / 1e3), "^", color="#27ae60", ms=9, mec="k", mew=0.6)
    ax.plot(*(sc.target_positions.T / 1e3), "*", color="gold", ms=15, mec="k", mew=0.8,
            label="targets (truth)", zorder=6)
    x, y, m, prim = out["x"] / 1e3, out["y"] / 1e3, out["m"][:, :2] / 1e3, out["prim"]
    for k in np.unique(prim):
        sel = prim == k
        ax.plot(np.where(sel, m[:, 0], np.nan), np.where(sel, m[:, 1], np.nan), "-",
                color=PRIM_COLOR[int(k)], lw=2.0)
    ax.plot(x, y, ":", color="k", lw=1.0, label="true track")
    for d in decs:
        if d["action"] in (ORBIT, LANDMARK, EXIT, RETURN):
            ax.annotate(f"{SHORT[d['action']]} {d['t'] / 60:.0f}'", (d["x"] / 1e3, d["y"] / 1e3),
                        xytext=(6, 4), textcoords="offset points", fontsize=8,
                        color=PRIM_COLOR[d["action"]], weight="bold")
    ax.plot(*(sc.base / 1e3), "s", color="k", ms=8, label="base")
    handles = [plt.Line2D([], [], color=PRIM_COLOR[k], lw=2.5, label=lab) for k, lab in
               ((0, "Transit"), (SWEEP, "Sweep"), (ORBIT, "Orbit"), (LANDMARK, "Landmark"),
                (EXIT, "Exit"))]
    h0, l0 = ax.get_legend_handles_labels()
    uniq = dict(zip(l0, h0))
    ax.legend(handles=handles + list(uniq.values()), fontsize=8, loc="upper right", ncol=2)
    xs = np.concatenate([x, m[:, 0]])
    ys = np.concatenate([y, m[:, 1]])
    ax.set_xlim(max(0, xs.min() - 6), min(60, xs.max() + 6))
    ax.set_ylim(max(0, ys.min() - 3), min(60, ys.max() + 6))
    ax.set_aspect("equal")
    ax.set_xlabel("east (km)")
    ax.set_ylabel("north (km)")
    ax.set_title("(a) believed track by primitive (solid), true track (dotted)", fontsize=10)

    # (b) uncertainty over time
    ax = fig.add_subplot(gs[0, 1])
    t = out["t"] / 60
    P = out["P"]
    sig = np.sqrt(np.sqrt(np.linalg.det(P[:, :2, :2])))
    err = np.hypot(out["x"] - out["m"][:, 0], out["y"] - out["m"][:, 1])
    ax.semilogy(t, sig, color="k", lw=1.5, label="position sigma (m)")
    ax.semilogy(t, np.maximum(err, 0.1), color="#7f8c8d", lw=0.8, label="true position error (m)")
    ax.semilogy(t, np.degrees(np.sqrt(P[:, 4, 4])) * 100, color="#e67e22", lw=1.3,
                label="heading-bias sigma (deg x 100)")
    ax.semilogy(t, np.sqrt(P[:, 5, 5]) * 1e4, color="#8e44ad", lw=1.3,
                label="airspeed-scale sigma (x 1e4)")
    down = ~out["gps_up"].astype(bool)
    ax.fill_between(t, 1e-1, 1e5, where=down, color="#f9e79f", alpha=0.5, lw=0,
                    label="GPS jammed (truth)")
    for d in decs:
        if d["action"] == ORBIT:
            ax.axvline(d["t"] / 60, color="#e67e22", lw=0.6, alpha=0.6)
    ax.set_ylim(0.5, 2e4)
    ax.set_xlim(0, t[-1])
    ax.set_xlabel("time (min)")
    ax.legend(fontsize=7.5, loc="upper left", ncol=2)
    ax.set_title("(b) uncertainty; orange lines mark Orbit decisions", fontsize=10)

    # (c) chosen plan's terms per decision
    ax = fig.add_subplot(gs[1, 1])
    idx = np.arange(len(decs))
    pos = np.zeros(len(decs))
    neg = np.zeros(len(decs))
    for k in TERMS:
        sign = -1 if k.startswith("c_") else 1
        v = np.array([d["top"][0][k] for d in decs]) * sign
        base = pos if sign > 0 else neg
        ax.bar(idx, v, bottom=base, color=TERM_COLOR[k], width=0.8,
               label=k.replace("_", " ") + (" (cost)" if sign < 0 else ""))
        if sign > 0:
            pos = pos + v
        else:
            neg = neg + v
    G = np.array([d["top"][0]["G"] for d in decs])
    ax.plot(idx, -G, "k.", ms=5, label="-G")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_yscale("symlog", linthresh=1.0)
    ax.set_xticks(idx)
    ax.set_xticklabels([SHORT[d["action"]] for d in decs], fontsize=6.5, rotation=90)
    ax.set_xlim(-0.6, len(decs) - 0.4)
    ax.set_ylabel("nats (symlog)")
    ax.legend(fontsize=7, ncol=4, loc="lower left")
    ax.set_title("(c) best plan's terms at each decision (gains up, costs down); "
                 "x labels: action taken", fontsize=10)

    # (d) baselines' picks and decision time
    ax = fig.add_subplot(gs[2, :])
    rows = (("full", 2), ("goal_only", 1), ("ce", 0))
    for mode, row in rows:
        for i, d in enumerate(decs):
            a = d["action"] if mode == "full" else d["picks"][mode]
            ax.text(i, row, SHORT[a], ha="center", va="center", fontsize=7,
                    color=PRIM_COLOR[a], weight="bold" if a != d["action"] or mode == "full"
                    else "normal")
    ax2 = ax.twinx()
    ax2.bar(idx, [d["time"] for d in decs], color="#bdc3c7", alpha=0.6, width=0.8)
    ax2.set_ylabel("decision time (s)", fontsize=8)
    ax.set_zorder(ax2.get_zorder() + 1)
    ax.patch.set_visible(False)
    ax.set_yticks([0, 1, 2])
    ax.set_yticklabels(["certainty-equiv.", "goal-only", "full (taken)"], fontsize=8)
    ax.set_ylim(-0.6, 2.6)
    ax.set_xlim(-0.6, len(decs) - 0.4)
    ax.set_xticks(idx)
    ax.set_xticklabels([f"{d['t'] / 60:.0f}" for d in decs], fontsize=6.5)
    ax.set_xlabel("decision (minutes into the mission)")
    ax.set_title("(d) first primitive each agent would take from the same evaluations "
                 "(grey bars: decision time)", fontsize=10)

    fig.suptitle(f"N4: mission EFE on calibrate_edge_noflow, seed 0, "
                 f"{len(decs)} decisions in {out['t_end'] / 60:.0f} min, "
                 f"true threat dwell {out['threat_dwell']:.0f} s", fontsize=12)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    return path


if __name__ == "__main__":
    out = run()
    p = figure(out)
    decs = out["decisions"]
    print(f"{len(decs)} decisions, mean {np.mean([d['time'] for d in decs]):.2f} s, "
          f"wall {out['wall']:.0f} s; outcome {out['outcome']}")
    print("actions:", " ".join(f"{d['t'] / 60:.0f}':{SHORT[d['action']]}" for d in decs))
    print("figure:", p)
