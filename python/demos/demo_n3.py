"""N3 demo: the same sweep over a target cell, flown twice in the
`reacquire_gps` fixture. Only the navigation differs.

Both runs enter the jammed zone on a straight leg, with no calibrating turn,
loiter about 12 minutes, then sweep cell (10, 13), which holds a target.
    tight: optical flow on; the position belief stays at about 200 m
    wide:  no optical flow; dead reckoning leaves a belief of about 2.7 km
The test pilot flies both sweeps over the true cell, using the truth (no
agent yet). The search map only knows the belief, so in the wide run the
detections are attributed to the wrong ground.

Run:  python -m demos.demo_n3      (writes documentation/figures/n3_demo.png)
"""

import math
import os

import numpy as np

from config import DEG
from estimation.search_map import SearchMap
from sim.flight import fly
from world.scenario import fixture

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "..", "documentation", "figures", "n3_demo.png")
CX, CY = 31500.0, 40500.0                     # center of cell (10, 13)


def legs():
    lanes = [(CX - 1100, +1, CY + 2000), (CX + 1100, -1, CY - 2000), (CX, +1, CY + 2000)]
    return [("straight", 330.0), ("goto", (24000.0, 38000.0)), ("orbit", (30 * DEG, 6)),
            ("goto", (CX - 1100, CY - 3500)), ("lanes", lanes), ("straight", 30.0)]


def run():
    out = {}
    for name, use in (("tight", ("gps", "flow", "camera")), ("wide", ("gps", "camera"))):
        sc = fixture("reacquire_gps")
        sc.zones.landmarks = []
        out[name] = fly(sc, legs(), seed=3, use=use, search=True, heading0=math.pi / 2)
    # one detection, belief widths from tight to wide (the attribution itself)
    widths = [0.0, 150.0, 300.0, 600.0, 1000.0, 1500.0, 2500.0]
    spread = []
    for sd in widths:
        sm = SearchMap(np.full((20, 20), 0.05), 3000.0)
        rec = sm.update(True, np.array([CX, CY]), np.eye(2) * sd ** 2)
        spread.append((sd, len(rec["cells"]), rec["complexity"], sm.cell_probs().max()))
    out["spread"] = np.array(spread)
    return out


def ellipse(mean, cov, k=2.0, n=80):
    vals, vecs = np.linalg.eigh(cov)
    a = np.linspace(0, 2 * np.pi, n)
    return mean[:, None] + vecs @ np.diag(k * np.sqrt(np.maximum(vals, 0))) @ np.vstack([np.cos(a), np.sin(a)])


def figure(out, path=FIG):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    fig = plt.figure(figsize=(16, 8.4))
    gs = fig.add_gridspec(2, 4, width_ratios=[1.2, 1.2, 1, 1], hspace=0.45, wspace=0.35,
                          left=0.04, right=0.98, top=0.93, bottom=0.08)
    ext = (20, 45, 30, 50)
    for col, name in enumerate(("tight", "wide")):
        r = out[name]
        sc, lk = r["scenario"], r["looks"]
        ax = fig.add_subplot(gs[:, col])
        p = r["search_map"].cell_probs()
        im = ax.imshow(p, origin="lower", extent=[0, 60, 0, 60], cmap="magma", vmin=0, vmax=1)
        for z in sc.zones.jammed:
            ax.add_patch(Polygon(z.vertices / 1000, closed=True, fc="none", ec="w", ls=":", lw=1))
        sel = r["leg"] >= 4
        ax.plot(r["x_true"][sel, 0] / 1000, r["x_true"][sel, 1] / 1000, c="w", lw=1.2,
                label="true sweep track")
        ax.plot(r["m"][sel, 0] / 1000, r["m"][sel, 1] / 1000, c="tab:cyan", lw=1.2, ls="--",
                label="believed sweep track")
        for l in (lk[0], lk[-1]):
            e = ellipse(l["m"], l["P"]) / 1000
            ax.plot(e[0], e[1], c="tab:cyan", lw=1)
        ax.plot([], [], c="tab:cyan", lw=1, label="2-sigma belief, first and last look")
        tp = sc.target_positions / 1000
        ax.scatter(tp[:, 0], tp[:, 1], marker="x", c="lime", s=80, lw=2, zorder=5, label="target (truth)")
        sd = np.mean([math.sqrt(np.linalg.eigvalsh(l["P"]).max()) for l in lk])
        err = np.mean([np.linalg.norm(l["true"] - l["m"]) for l in lk])
        ax.set_xlim(ext[:2]); ax.set_ylim(ext[2:])
        ax.set_title(f"{name}: belief sigma {sd:.0f} m, actual error {err:.0f} m\n"
                     f"target cell ends at p = {p[13, 10]:.2f} (prior 0.50)", fontsize=10)
        ax.set_xlabel("east (km)"); ax.set_ylabel("north (km)")
        ax.legend(fontsize=7, loc="lower left")
        if col == 1:
            cb = fig.colorbar(im, ax=ax, fraction=0.04, pad=0.02)
            cb.set_label("P(target in cell)")

    a = fig.add_subplot(gs[0, 2:])
    for name, col in (("tight", "tab:blue"), ("wide", "tab:red")):
        lk = out[name]["looks"]
        t0 = lk[0]["t"]
        tt = np.array([(l["t"] - t0) / 60 for l in lk])
        tgt = np.array([l["cell_probs"][13, 10] for l in lk])
        other = np.array([np.max(np.where(np.arange(400).reshape(20, 20) == 13 * 20 + 10,
                                          0.0, l["cell_probs"])) for l in lk])
        a.plot(tt, tgt, c=col, lw=2, label=f"{name}: the target's cell")
        a.plot(tt, other, c=col, lw=1, ls="--", label=f"{name}: best other cell")
        det = np.array([l["detect"] for l in lk])
        a.scatter(tt[det], tgt[det], c=col, s=30, edgecolors="k", zorder=5)
    a.set_ylim(0, 1)
    a.set_xlabel("time into the sweep (min); dots = detections")
    a.set_ylabel("P(target in cell)")
    a.set_title("Same sweep, same looks: the wide belief credits the wrong cell", fontsize=10)
    a.legend(fontsize=7, ncol=2, loc="upper left")

    s = out["spread"]
    a = fig.add_subplot(gs[1, 2])
    a.plot(s[:, 0] / 1000, s[:, 1], "o-", c="k")
    a.set_xlabel("belief sigma (km)"); a.set_ylabel("cells touched")
    a.set_title("One detection: cells it is spread over", fontsize=10)
    a = fig.add_subplot(gs[1, 3])
    a.plot(s[:, 0] / 1000, s[:, 2], "o-", c="tab:purple", label="information (sum of KL)")
    a.plot(s[:, 0] / 1000, s[:, 3] - 0.05, "s--", c="tab:orange", label="largest rise in a cell")
    a.set_xlabel("belief sigma (km)"); a.set_ylabel("nats  /  probability")
    a.set_title("...and what it teaches", fontsize=10)
    a.legend(fontsize=7)

    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


if __name__ == "__main__":
    out = run()
    for name in ("tight", "wide"):
        r = out[name]
        lk = r["looks"]
        print(f"{name}: looks {len(lk)}, detections {sum(l['detect'] for l in lk)}, "
              f"target cell p = {r['search_map'].cell_probs()[13, 10]:.3f}, "
              f"max |F - surprise| {max(abs(l['F'] - l['surprise']) for l in lk):.1e}")
    print("figure:", figure(out))
