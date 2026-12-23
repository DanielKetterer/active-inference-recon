"""N8 batch 1: the encounter set and the tracker on it. Every number printed
and drawn is computed here from the simulation.

    python -m demos.demo_n8_traffic        # about a minute; writes the figure
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                          # noqa: E402
import numpy as np                                                       # noqa: E402

from config import Config                                                # noqa: E402
from estimation.traffic_imm import MODES, Tracks                         # noqa: E402
from sensors import Truth                                                # noqa: E402
from sensors.traffic import TrafficSensor                                # noqa: E402
from world.traffic import (FUTURES, TrafficField, encounter, separation_lost, _futures)  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), "..", "..", "documentation", "figures", "n8_traffic.png")
INK, FORCED, FREE = "#222222", "#c2571a", "#2a6f97"
INTENT = ("#444444", "#2a6f97", "#c2571a", "#5b8c3e")


def hold_course(cfg, e, seed, T=None):
    """The aircraft holds course. Returns (lost separation, per-second log)."""
    V, h0 = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    a, sensor, tr = e.intruder(cfg), TrafficSensor(cfg, np.random.default_rng([seed, 2])), Tracks(cfg)
    lost, log = False, []
    for k in range(int((T or cfg.encounters.duration) * 10)):
        t = 0.1 * k
        own = np.array([V * t, 0.0, h0])
        lost |= bool(separation_lost(cfg, a.pos - own))
        if k % 10 == 0:
            tr.observe(t, sensor.read(Truth(t, own[0], own[1], V, 0.0, 0.0, np.zeros(2), h=h0,
                                            intruders=[(0, a.pos.copy(), a.velocity)])), own, 0.0)
            if tr.live:
                f = next(iter(tr.live.values()))
                m, P = f.moments()
                d = a.pos - m[:3]
                log.append((t, a.intent, *f.mu, np.linalg.norm(d),
                            d @ np.linalg.solve(P[:3, :3], d), len(tr.live)))
        a.step(0.1)
    return lost, np.array(log)


def main():
    cfg = Config()
    E = [encounter(s, cfg) for s in range(200)]
    forced = np.array([e.forced for e in E])
    runs = [hold_course(cfg, e, e.seed) for e in E]
    lost = np.array([r[0] for r in runs])
    print(f"holding course loses separation in {lost.mean():.0%} of 200 encounters "
          f"(forced {lost[forced].mean():.0%}, free {lost[~forced].mean():.0%})")
    late = np.concatenate([r[1][10:60] for r in runs])
    print(f"tracker, 10 to 60 s: median position error {np.median(late[:, 6]):.0f} m, mean "
          f"normalized square {late[:, 7].mean():.2f} (3 if its model were exact), one track "
          f"{np.mean(late[:, 8] == 1):.1%} of the time")
    for t in (10, 20, 30):
        r = np.array([run[1][t][2:6].max() for run in runs if len(run[1]) > t])
        print(f"  top intent at {t} s: mean probability {r.mean():.2f}, at least 0.9 in {np.mean(r >= .9):.0%}")

    fig, ax = plt.subplots(2, 2, figsize=(11, 9.2))
    p = np.array([e.pos for e in E]) / 1000
    a = ax[0, 0]
    half = cfg.sensors.traffic_half_fov
    th = np.linspace(-half, half, 200)
    R = cfg.sensors.traffic_max_range / 1000
    a.fill(np.r_[0, R * np.cos(th)], np.r_[0, R * np.sin(th)], color="#eeeeee", zorder=0)
    for sel, c, lab in ((forced, FORCED, "forced: turning away loses sight"), (~forced, FREE, "free: stays in view")):
        a.scatter(p[sel, 0], p[sel, 1], s=16, color=c, label=f"{lab} ({sel.sum()})")
    a.annotate("", (1.6, 0), (0, 0), arrowprops=dict(arrowstyle="-|>", color=INK, lw=2))
    a.set(title="Where the 200 intruders start (grey: field of regard)", xlabel="ahead (km)", ylabel="left (km)", aspect="equal")
    a.legend(loc="lower left", fontsize=8, frameon=False)

    e = E[0]
    t = np.arange(0, 60.5, 0.5)
    fut = _futures(cfg, np.array([e.pos]), np.array([e.psi]), np.array([e.speed]), t)[0] / 1000
    own = np.stack([cfg.airframe.v_cruise * t, 0 * t, 0 * t], 1) / 1000
    a = ax[0, 1]
    a.plot(own[:, 0], own[:, 1], color=INK, lw=2)
    a.annotate("aircraft", own[-1, :2], xytext=(4, 4), textcoords="offset points", fontsize=9)
    names = ("straight", "left", "right", "climb", "descend")
    offs = {0: (8, 0), 1: (4, 4), 2: (4, 4), 3: (8, -12), 4: (8, -24)}
    for k, f in enumerate(FUTURES):
        bad = separation_lost(cfg, (fut[k] - own) * 1000)
        a.plot(fut[k, :, 0], fut[k, :, 1], color=INTENT[f[0]], lw=1.5)
        a.scatter(fut[k, bad, 0], fut[k, bad, 1], s=22, color="#b3202a", zorder=3)
        a.annotate(names[k] + (" (loses)" if bad.any() else ""), fut[k, -1, :2], xytext=offs[k],
                   textcoords="offset points", fontsize=9, color=INTENT[f[0]])
    a.set(title="Encounter 0: five futures, 60 s (red: separation lost)", xlabel="ahead (km)", ylabel="left (km)", aspect="equal")
    a.margins(0.15)

    i = next(i for i, r in enumerate(runs) if E[i].intent in (1, 2) and 20 <= E[i].intruder(cfg).left <= 35)
    log = runs[i][1][:61]
    a = ax[1, 0]
    for j in range(4):
        a.plot(log[:, 0], log[:, 2 + j], color=INTENT[j], lw=1.8, label=MODES[j])
    for k in np.flatnonzero(np.diff(log[:, 1])):
        a.axvline(log[k + 1, 0], color=INK, lw=1, ls=":")
        a.annotate(f"truth switches to {MODES[int(log[k + 1, 1])]}", (log[k + 1, 0], 1.03), fontsize=8, ha="center",
                   annotation_clip=False)
    a.axhline(0.9, color="#999999", lw=0.8)
    a.set(title=f"Encounter {i}: the tracker's belief (truth starts {MODES[E[i].intent]})\n", xlabel="time (s)", ylabel="probability", ylim=(0, 1.02))
    a.legend(fontsize=8, frameon=False)

    a, f = ax[1, 1], TrafficField(0, 60000.0, cfg)
    for r in range(9):
        x, y = (r % 3) * 20, (r // 3) * 20
        a.add_patch(plt.Rectangle((x, y), 20, 20, fc="#f3d9c9" if f.busy[r] else "#ffffff", ec="#999999"))
        a.text(x + 10, y + 10, f"{f.rate(r) * 3600:.0f} per hour", ha="center", va="center", fontsize=9)
    a.set(title="Seed 0: true encounter rate by region", xlim=(0, 60), ylim=(0, 60), xlabel="east (km)", ylabel="north (km)", aspect="equal")
    fig.tight_layout()
    fig.savefig(OUT, dpi=110)


if __name__ == "__main__":
    main()
