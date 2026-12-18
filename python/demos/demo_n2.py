"""N2 demo: the navigation filter on the `calibrate_edge` route, plus the
50-seed consistency check.

The test pilot still steers by truth (no agent until N4). The filter sees only
sensor outputs. The figure shows:
    - the believed track and its 2-sigma ellipses beside the true track
    - position uncertainty growing in the zone and collapsing on exit
    - wind, heading bias and airspeed scale converging during the GPS orbit
    - free energy per update
    - consistency over 50 seeds, per state, inside and outside zones

Run:  python -m demos.demo_n2      (writes documentation/figures/n2_demo.png)
"""

import math
import os

import numpy as np

from config import DEG
from estimation import nav_ekf as ne
from sim.flight import fly, nees
from world.scenario import fixture, generate

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "..", "documentation", "figures", "n2_demo.png")


def demo_route():
    cx, cy = 28500.0, 40500.0
    return [("goto", (30000.0, 18500.0)), ("orbit", (45 * DEG, 1.0)),
            ("goto", (30000.0, 38000.0)),
            ("lanes", [(cx - 1100, +1, cy + 2000), (cx + 1100, -1, cy - 2000), (cx, +1, cy + 2000)]),
            ("goto", (34000.0, 28500.0)), ("goto", (31500.0, 1500.0))]


def consistency_route(sc):
    z = sc.zones.jammed[0]
    c, b = z.centroid, np.asarray(sc.base)
    d = (c - b) / np.linalg.norm(c - b)
    clip = lambda p: tuple(np.clip(p, 1500, sc.area - 1500))
    return [("goto", clip(c - d * (z.across / 2 + 3000))), ("orbit", (45 * DEG, 1.0)),
            ("goto", tuple(c)), ("orbit", (30 * DEG, 1.0)),
            ("goto", clip(c + d * (z.across / 2 + 3000))), ("straight", 60.0),
            ("goto", tuple(b))]


def run(seeds=50):
    demo = fly(fixture("calibrate_edge"), demo_route(), seed=0)
    no_orbit = fly(fixture("calibrate_edge"), [l for l in demo_route() if l[0] != "orbit"], seed=0)
    demo["no_orbit"] = no_orbit
    norm = {True: [], False: []}
    for s in range(seeds):
        sc = generate(s)
        r = fly(sc, consistency_route(sc), seed=s)
        e = r["x_true"] - r["m"]
        v = np.einsum("tii->ti", r["P"])
        for reg in (True, False):
            sel = r["gps_up"] == reg
            sel[:60] = False
            norm[reg].append(e[sel, :6] ** 2 / v[sel, :6])
    norm = {k: np.vstack(v).mean(0) for k, v in norm.items()}
    return demo, norm


def ellipse(mean, cov, k=2.0, n=60):
    vals, vecs = np.linalg.eigh(cov)
    a = np.linspace(0, 2 * np.pi, n)
    pts = (vecs @ np.diag(k * np.sqrt(np.maximum(vals, 0))) @ np.vstack([np.cos(a), np.sin(a)]))
    return mean[:, None] + pts


def figure(demo, norm, path=FIG):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle

    sc = demo["scenario"]
    t = demo["t"] / 60.0
    xt, m, P, up = demo["x_true"], demo["m"], demo["P"], demo["gps_up"].astype(bool)
    fig = plt.figure(figsize=(16, 9.2))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.15, 1, 1], hspace=0.6, wspace=0.38,
                          left=0.05, right=0.98, top=0.95, bottom=0.07)

    def shade(a):
        lo = None
        for i in range(len(t)):
            if not up[i] and lo is None:
                lo = t[i]
            if (up[i] or i == len(t) - 1) and lo is not None:
                a.axvspan(lo, t[i], color="0.85", lw=0)
                lo = None

    # map
    ax = fig.add_subplot(gs[:, 0])
    for z in sc.zones.jammed:
        ax.add_patch(Polygon(z.vertices / 1000, closed=True, fc="0.6", ec="0.3", alpha=0.3,
                             label="jammed zone"))
    for i, z in enumerate(sc.zones.threats):
        ax.add_patch(Circle(z.center / 1000, z.radius / 1000, fc="none", ec="crimson", ls="--",
                            label="threat zone" if i == 0 else None))
    lms = np.array([l.position for l in sc.zones.landmarks]) / 1000
    ax.scatter(lms[:, 0], lms[:, 1], marker="^", c="navy", s=60, zorder=5, label="landmark")
    ax.plot(xt[:, 0] / 1000, xt[:, 1] / 1000, c="k", lw=1.0, label="true track")
    ax.plot(m[:, 0] / 1000, m[:, 1] / 1000, c="tab:orange", lw=1.0, ls="--", label="believed track")
    for i in range(0, len(t), 45):
        if not up[i]:
            e = ellipse(m[i, :2], 400 * P[i, :2, :2]) / 1000
            ax.plot(e[0], e[1], c="tab:orange", lw=0.8, alpha=0.8)
    ax.plot([], [], c="tab:orange", lw=0.8, label="2-sigma ellipse x20, in zone (every 45 s)")
    ax.set_xlim(15, 45); ax.set_ylim(0, 48); ax.set_aspect("equal")
    ax.set_xlabel("east (km)"); ax.set_ylabel("north (km)")
    ax.set_title("Belief vs truth, 'calibrate_edge' (pilot reads truth; filter does not)", fontsize=10)
    ax.legend(fontsize=7, loc="lower right")

    # position sigma
    a = fig.add_subplot(gs[0, 1])
    shade(a)
    sig = np.sqrt(0.5 * (P[:, 0, 0] + P[:, 1, 1]))
    err = np.hypot(*(xt[:, :2] - m[:, :2]).T) / math.sqrt(2)
    a.semilogy(t, sig, c="tab:orange", label="position sigma (belief)")
    a.semilogy(t, err, c="k", lw=0.6, alpha=0.6, label="actual error / sqrt 2")
    no = demo["no_orbit"]
    a.semilogy(no["t"] / 60, np.sqrt(0.5 * (no["P"][:, 0, 0] + no["P"][:, 1, 1])),
               c="tab:red", lw=1, label="sigma, same route without the orbit")
    a.set_xlabel("time (min)"); a.set_ylabel("m")
    a.set_title("Position: grows in the zone (grey, this run), collapses on exit", fontsize=10)
    a.legend(fontsize=7)

    # wind
    a = fig.add_subplot(gs[0, 2])
    shade(a)
    ww = np.array([ne.wind_world(m[i], P[i]) [0] for i in range(len(t))])
    ws = np.array([np.sqrt(np.diag(ne.wind_world(m[i], P[i])[1])) for i in range(len(t))])
    for j, (lab, col) in enumerate((("w_x", "tab:blue"), ("w_y", "tab:green"))):
        a.plot(t, ww[:, j], c=col, lw=1, label=f"{lab} belief")
        a.fill_between(t, ww[:, j] - 2 * ws[:, j], ww[:, j] + 2 * ws[:, j], color=col, alpha=0.15)
        a.axhline(sc.wind_steady[j], c=col, ls=":", lw=1.2)
    a.set_ylim(-15, 25)
    a.set_xlabel("time (min)"); a.set_ylabel("m/s")
    a.set_title("Wind (dotted: truth). The orbit at minute 3 pins it", fontsize=10)
    a.legend(fontsize=7, loc="upper right")

    # bias and scale
    a = fig.add_subplot(gs[1, 1])
    shade(a)
    sb = np.sqrt(P[:, ne.IB, ne.IB])
    a.plot(t, np.degrees(m[:, ne.IB]), c="tab:purple")
    a.fill_between(t, np.degrees(m[:, ne.IB] - 2 * sb), np.degrees(m[:, ne.IB] + 2 * sb),
                   color="tab:purple", alpha=0.2)
    a.axhline(np.degrees(sc.heading_bias), c="tab:purple", ls=":")
    a.set_xlabel("time (min)"); a.set_ylabel("deg")
    a.set_title("Heading bias b, +-2 sigma (dotted: truth)", fontsize=10)
    a = fig.add_subplot(gs[1, 2])
    shade(a)
    sk = np.sqrt(P[:, ne.IK, ne.IK])
    a.plot(t, 100 * m[:, ne.IK], c="tab:brown")
    a.fill_between(t, 100 * (m[:, ne.IK] - 2 * sk), 100 * (m[:, ne.IK] + 2 * sk),
                   color="tab:brown", alpha=0.2)
    a.axhline(100 * sc.airspeed_scale, c="tab:brown", ls=":")
    a.set_xlabel("time (min)"); a.set_ylabel("%")
    a.set_title("Airspeed scale k, +-2 sigma (dotted: truth)", fontsize=10)

    # free energy
    a = fig.add_subplot(gs[2, 1])
    cols = {"gps_pos": "tab:blue", "gps_vel": "tab:cyan", "flow": "tab:purple", "landmark": "navy"}
    for kind, col in cols.items():
        pts = [(f["t"] / 60, f["F"]) for f in demo["fe"] if f["kind"] == kind]
        if pts:
            pts = np.array(pts)
            a.scatter(pts[:, 0], pts[:, 1], s=3, c=col, label=kind)
    a.set_xlabel("time (min)"); a.set_ylabel("F (nats)")
    a.set_title("Free energy per update (= surprise, to 1e-8)", fontsize=10)
    a.legend(fontsize=7, markerscale=3, ncol=2)

    # consistency
    a = fig.add_subplot(gs[2, 2])
    names = ["x", "y", "w'_x", "w'_y", "b", "k"]
    xs = np.arange(6)
    a.bar(xs - 0.2, norm[True], 0.4, label="outside zones", color="tab:blue")
    a.bar(xs + 0.2, norm[False], 0.4, label="inside zones", color="tab:orange")
    a.axhline(1.0, c="k", lw=1)
    a.set_xticks(xs); a.set_xticklabels(names)
    a.set_ylabel("mean (error^2 / variance)")
    a.set_title("Consistency, 50 seeds: 1 = honest, <1 = conservative", fontsize=10)
    a.legend(fontsize=7)

    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


if __name__ == "__main__":
    demo, norm = run()
    fe = demo["fe"]
    print(f"updates {len(fe)}, max |F - surprise| {max(abs(f['F'] - f['surprise']) for f in fe):.1e}")
    print("normalized error per state, outside:", np.round(norm[True], 2))
    print("normalized error per state, inside: ", np.round(norm[False], 2))
    print("figure:", figure(demo, norm))
