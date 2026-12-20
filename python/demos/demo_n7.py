"""N7 demo: the 6-DOF model and its autopilot against the 3-DOF model, and
the emergency maneuver funnels (the pilot check in HANDOFF.md).

Panels:
  (a) steady 45 deg turns in still air, closure mass and MTOW: 6-DOF ground
      tracks over the 3-DOF prediction
  (b) a 30 deg turn in a 25 m/s wind with moderate turbulence: the 6-DOF
      trochoid over the 3-DOF trochoid (steady wind only)
  (c) roll-in to 45 deg: bank (6-DOF vs the 3-DOF first-order lag) and the
      aileron against its limit
  (d) the 25 m/s turbulent turn: altitude error and airspeed
  (e) a commanded 60 deg level turn at full power: altitude and C_L against
      the stall-margin line, closure mass vs MTOW
  (f, g) the six maneuver funnels at closure mass (top and side views): 30
      fresh turbulent runs and the funnel's 2-D boundary at each sample

Every curve is computed here from the models; the funnels are read from
documentation/results/n7_funnels.npz (python -m experiments.n7_funnels).

Run:  python -m demos.demo_n7      (writes documentation/figures/n7_demo.png)
"""

import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse

from config import Config, DEG, G0
from aircraft.dynamics6dof import (Dynamics6DOF, IDX, rot_body_to_ned, to_world,
                                   wind_world_to_ned, SaturationLog)
from aircraft.autopilot import Autopilot, fly, from_3dof
from aircraft.guidance3dof import Guidance3DOF, State3
from aircraft.maneuvers import REPERTOIRE, fly_maneuver
from world.gust3d import BatchDryden

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "..", "documentation", "figures", "n7_demo.png")
NPZ = os.path.join(HERE, "..", "..", "documentation", "results", "n7_funnels.npz")
MAN_COLOR = dict(continue_="#7f8c8d", break_left="#2e86de", break_right="#c0392b",
                 pull_up="#27ae60", descend="#8e44ad", shear_escape="#e67e22")


def color(name):
    return MAN_COLOR["continue_" if name == "continue" else name]


def fly_both(cfg, mass, phi3, T, wind_w=(0.0, 0.0), intensity=None, seed=0):
    """Fly one 3-DOF command (bank phi3(t) in the 3-DOF convention, cruise
    speed, mission altitude) on both models from the same start (north)."""
    V, h0 = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    m = Dynamics6DOF(cfg)
    m.mass0 = mass
    x0 = m.trim_level(V, mass)["x"]
    w_ned = wind_world_to_ned(wind_w)[0]
    x0[:, 3:6] += rot_body_to_ned(x0[:, IDX["quat"]])[0].T @ w_ned
    ap = Autopilot(m)
    gusts = None if intensity is None else BatchDryden(1, cfg, intensity, dt=cfg.sim.dt_6dof,
                                                       rng=np.random.default_rng(seed))
    log = SaturationLog(1)
    _, H = fly(m, ap, x0, lambda t, x, a: from_3dof(phi3(t), V, h0), T, wind_ned=w_ned,
               gusts=gusts, log=log, every=5)
    xe, yn = H["x"][:, 0, 1], H["x"][:, 0, 0]
    g3 = Guidance3DOF(cfg)
    s = State3(x=0.0, y=0.0, V=V, psi=math.pi / 2, phi=0.0, fuel_burned=0.0)
    tr = [(0.0, 0.0, 0.0)]
    for k in range(int(round(T / 0.05))):
        s, _ = g3.step(s, phi3(k * 0.05), V, wind_w, 0.05)
        tr.append((s.x, s.y, s.phi))
    return H, np.array([xe, yn]).T, np.array(tr), log, m


def main():
    cfg = Config()
    af = cfg.airframe
    mc = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity
    V, h0 = af.v_cruise, cfg.atmosphere.altitude
    fig = plt.figure(figsize=(17, 15))
    gs = fig.add_gridspec(3, 4, hspace=0.42, wspace=0.55)

    # (a) steady 45 deg turns, still air
    ax = fig.add_subplot(gs[0, 0])
    for mass, lab, c in ((mc, "closure", "#2e86de"), (af.mass_mtow, "MTOW", "#c0392b")):
        H, tr6, tr3, _, _ = fly_both(cfg, mass, lambda t: 45 * DEG, 150.0)
        ax.plot(tr6[:, 0] / 1e3, tr6[:, 1] / 1e3, color=c, lw=2, label=f"6-DOF, {lab}")
    ax.plot(tr3[:, 0] / 1e3, tr3[:, 1] / 1e3, "k--", lw=1, label="3-DOF")
    ax.set_aspect("equal")
    ax.set_title("(a) 45 deg turn, still air (left turn,\n3-DOF convention)")
    ax.set_xlabel("east (km)")
    ax.set_ylabel("north (km)")
    ax.legend(fontsize=8)

    # (b) 25 m/s wind, moderate turbulence
    ax = fig.add_subplot(gs[0, 1])
    Hw, tr6, tr3, logw, _ = fly_both(cfg, mc, lambda t: 30 * DEG, 240.0, wind_w=(25.0, 0.0),
                                     intensity="moderate", seed=3)
    ax.plot(tr6[:, 0] / 1e3, tr6[:, 1] / 1e3, color="#2e86de", lw=1.5,
            label="6-DOF, moderate turbulence")
    ax.plot(tr3[:, 0] / 1e3, tr3[:, 1] / 1e3, "k--", lw=1, label="3-DOF, steady wind")
    ax.annotate("", xy=(2.0, -1.0), xytext=(0.0, -1.0),
                arrowprops=dict(arrowstyle="->", color="0.4"))
    ax.text(0.0, -0.8, "wind 25 m/s", color="0.4", fontsize=8)
    ax.set_aspect("equal")
    ax.set_title("(b) 30 deg turn, 25 m/s wind")
    ax.set_xlabel("east (km)")
    ax.legend(fontsize=8, loc="upper left")

    # (c) roll-in
    ax = fig.add_subplot(gs[0, 2])
    Hr, _, tr3, logr, _ = fly_both(cfg, mc, lambda t: 45 * DEG if t > 0.5 else 0.0, 6.0)
    t3 = np.arange(len(tr3)) * 0.05
    ax.plot(Hr["t"], -np.degrees(Hr["phi"][:, 0]), color="#2e86de", lw=2,
            label="6-DOF bank (3-DOF sign)")
    ax.plot(t3, np.degrees(tr3[:, 2]), "k--", label="3-DOF bank (tau 1 s)")
    ax.axhline(45, color="0.7", lw=0.8)
    ax2 = ax.twinx()
    ax2.plot(Hr["t"], np.degrees(Hr["x"][:, 0, 13]), color="#e67e22", lw=1, label="aileron")
    ax2.axhline(-np.degrees(cfg.limits.aileron_max), color="#e67e22", ls=":", lw=1)
    ax2.set_ylabel("aileron (deg)", color="#e67e22")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("bank (deg)")
    s = logr.summary(0)["aileron"]
    ax.set_title(f"(c) roll-in to 45 deg; aileron at its\nlimit {s['position_s']:.2f} s, "
                 f"rate-limited {s['rate_s']:.2f} s")
    ax.legend(fontsize=8, loc="center right")

    # (d) turbulent turn, altitude and airspeed
    ax = fig.add_subplot(gs[0, 3])
    ax.plot(Hw["t"], -Hw["x"][:, 0, 2] - h0, color="#2e86de", lw=1, label="altitude error (m)")
    ax.set_ylabel("altitude error (m)")
    ax.set_xlabel("t (s)")
    ax2 = ax.twinx()
    ax2.plot(Hw["t"], Hw["Va"][:, 0], color="#c0392b", lw=0.6, label="airspeed")
    ax2.axhline(V, color="#c0392b", ls=":", lw=1)
    ax2.set_ylabel("airspeed (m/s)", color="#c0392b")
    sw = logw.summary(0)
    ax.set_title("(d) the 25 m/s turbulent turn: altitude\nand airspeed hold (surfaces "
                 f"saturated {sum(sw[k]['position_s'] + sw[k]['rate_s'] for k in ('aileron', 'elevator', 'rudder')):.2f} s)")

    # (e) MTOW 60 deg
    ax = fig.add_subplot(gs[1, 0])
    m = Dynamics6DOF(cfg)
    masses = np.array([mc, af.mass_mtow])
    x0 = np.vstack([m.trim_level(V, mm)["x"] for mm in masses])
    m.mass0 = masses
    ap = Autopilot(m)
    _, Hm = fly(m, ap, x0, lambda t, x, a: {"phi": 60 * DEG, "h": h0, "throttle": 1.0}, 30.0,
                every=10)
    cl_margin = cfg.aero.C_L_max / cfg.limits.stall_margin ** 2
    for i, (lab, c) in enumerate((("closure", "#2e86de"), ("MTOW", "#c0392b"))):
        ax.plot(Hm["t"], -Hm["x"][:, i, 2] - h0, color=c, lw=2, label=f"altitude, {lab}")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("altitude change (m)")
    ax2 = ax.twinx()
    _, _, aux = None, None, None
    for i, c in enumerate(("#2e86de", "#c0392b")):
        qS = 0.5 * m.rho(-Hm["x"][:, i, 2]) * Hm["Va"][:, i] ** 2 * m.S
        CL = Hm["n_z"][:, i] * (masses[i] - Hm["x"][:, i, 17]) * G0 / qS
        ax2.plot(Hm["t"], CL / cl_margin, color=c, ls=":", lw=1.2)
    ax2.axhline(1.0, color="k", lw=0.8)
    ax2.set_ylabel("C_L / stall-margin line (dotted)")
    ax2.set_ylim(0.4, 1.1)
    ax.legend(fontsize=8, loc="lower left")
    ax.set_title("(e) 60 deg level turn, full power:\nMTOW sinks on the stall margin")

    # (f, g) funnels
    data = np.load(NPZ)
    axt = fig.add_subplot(gs[1, 1:3])
    axs = fig.add_subplot(gs[1, 3])
    axs2 = fig.add_subplot(gs[2, 0:2])
    for name in REPERTOIRE:
        c = color(name)
        t = data[f"closure/{name}/t"]
        mean = data[f"closure/{name}/mean"]
        cov = data[f"closure/{name}/cov"]
        r = data[f"closure/{name}/meta"][0]
        fresh = fly_maneuver(name, 30, cfg=cfg, intensity="moderate", seed=9100)
        tr = fresh["track"]
        for j in range(tr.shape[1]):
            axt.plot(tr[:, j, 0], tr[:, j, 1], color=c, lw=0.3, alpha=0.6)
            axs2.plot(tr[:, j, 0], tr[:, j, 2], color=c, lw=0.3, alpha=0.6)
        for k in range(0, len(t), 4):
            for a_, ij in ((axt, (0, 1)), (axs2, (0, 2))):
                C = cov[k][np.ix_(ij, ij)] * r * r
                w, v = np.linalg.eigh(C)
                ang = np.degrees(np.arctan2(v[1, 1], v[0, 1]))
                a_.add_patch(Ellipse(mean[k, list(ij)], 2 * np.sqrt(w[1]), 2 * np.sqrt(w[0]),
                                     angle=ang, fill=False, ec=c, lw=0.6))
        axt.plot(mean[:, 0], mean[:, 1], color=c, lw=1.8, label=name)
        axs2.plot(mean[:, 0], mean[:, 2], color=c, lw=1.8, label=name)
        inside = (np.sqrt(np.max(np.einsum("kni,kij,knj->kn", tr - mean[:, None],
                                           np.linalg.inv(cov), tr - mean[:, None]), 0)) <= r)
        axs.bar(name, inside.mean(), color=c)
    axt.set_aspect("equal")
    axt.set_xlabel("along track (m)")
    axt.set_ylabel("cross track, right (m)")
    axt.set_title("(f) funnels over 10 s, closure mass, moderate turbulence (top): 30 fresh "
                  "runs each,\nfunnel boundary every second")
    axt.legend(fontsize=8, ncol=3)
    axs2.set_xlabel("along track (m)")
    axs2.set_ylabel("climb (m)")
    axs2.set_title("(g) the same funnels, side view")
    axs.axhline(0.95, color="k", lw=0.8)
    axs.set_ylim(0.8, 1.01)
    axs.set_title("share of these 30 runs inside\n(test 5 uses 400; line at 0.95)")
    axs.tick_params(axis="x", rotation=60, labelsize=8)

    # (h) MTOW funnels, top view, means and end boundaries
    ax = fig.add_subplot(gs[2, 2:4])
    for mname, ls in (("closure", "-"), ("mtow", "--")):
        for name in REPERTOIRE:
            mean = data[f"{mname}/{name}/mean"]
            ax.plot(mean[:, 0], mean[:, 2] if name in ("pull_up", "descend", "shear_escape")
                    else mean[:, 1], color=color(name), ls=ls, lw=1.5,
                    label=f"{name}" if mname == "closure" else None)
    ax.set_xlabel("along track (m)")
    ax.set_ylabel("cross track (turns) or climb (vertical maneuvers), m")
    sink = -data["mtow/break_right/mean"][-1, 2]
    ax.set_title(f"(h) funnel means, closure mass (solid) vs MTOW (dashed): the MTOW break "
                 f"turns\nsink {sink:.0f} m in 10 s and widen; pull-up and shear escape climb less")
    ax.legend(fontsize=8, ncol=2)
    fig.suptitle("N7: 6-DOF model and autopilot against the 3-DOF model, and the emergency "
                 "maneuver funnels (Reaper-class mass and size, generic aerodynamics)", fontsize=13, y=0.93)
    os.makedirs(os.path.dirname(FIG), exist_ok=True)
    fig.savefig(FIG, dpi=110, bbox_inches="tight")
    print("wrote", os.path.abspath(FIG))


if __name__ == "__main__":
    main()
