"""N1 demo: a scripted flight through the `calibrate_edge` fixture.

There is no agent yet. A scripted test pilot flies a fixed route, and it
steers by the TRUE position. That is allowed only because it is a test
harness, not the agent. Every sensor runs and is logged, so the figure shows
what N2 onward will have to work with:
    - the aircraft and its fuel over the route
    - GPS dropping out inside the jammed zone
    - the hidden heading bias and airspeed scale in the raw sensor errors
    - turbulence matching its specification

Run:  python -m demos.demo_n1        (writes documentation/figures/n1_demo.png)
"""

import math
import os

import numpy as np

from config import Config, DEG
from aircraft.guidance3dof import Guidance3DOF, State3, wrap, heading_hold_bank
from world.scenario import fixture
from world.wind import DrydenTurbulence, Wind, dryden_psd
from sensors import Truth
from sensors.gps import GPS
from sensors.air_data import AirData
from sensors.heading import Heading
from sensors.inertial import Inertial
from sensors.optical_flow import OpticalFlow
from sensors.landmark import LandmarkFix
from sensors.camera import Camera
from sensors.traffic import TrafficSensor

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "..", "documentation", "figures", "n1_demo.png")


def route(sc):
    """(kind, payload) legs: 'goto' (x, y), 'orbit' (bank, turns),
    'sweep' list of lane waypoints."""
    base = sc.base
    cx, cy = 28500.0, 40500.0                   # cell (9, 13): high prior, inside the zone
    # racetrack: north-south lanes (x, direction, y_end) 2.2 km apart, twice
    # the 45 deg turn radius, run out past the cell so turns happen outside it
    lanes = [(cx - 1100, +1, cy + 2000), (cx + 1100, -1, cy - 2000),
             (cx, +1, cy + 2000)]
    return [("goto", (30000.0, 18500.0)),       # just outside the zone's south edge
            ("orbit", (45 * DEG, 1.0)),         # the turn that makes calibration possible (R1)
            ("goto", (30000.0, 38000.0)),       # into the jammed zone
            ("sweep", lanes),
            ("goto", (34000.0, 28500.0)),       # pass landmark L2 on the way out
            ("goto", (float(base[0]), float(base[1])))]


def run(name="calibrate_edge", seed=0, dt=0.1, max_time=4 * 3600.0):
    cfg = Config()
    sc = fixture(name, cfg)
    rng = np.random.default_rng(seed)
    g = Guidance3DOF(cfg)
    turb = DrydenTurbulence(cfg, sc.turbulence, dt=dt, rng=np.random.default_rng(seed + 1))
    wind = Wind(sc.wind_steady, turb)
    sens = {"gps": GPS(cfg, sc.zones, rng), "air": AirData(cfg, sc.airspeed_scale, rng),
            "heading": Heading(cfg, sc.heading_bias, rng), "ins": Inertial(cfg, rng, dt),
            "flow": OpticalFlow(cfg, rng), "landmark": LandmarkFix(cfg, sc.zones, rng),
            "camera": Camera(cfg, sc.target_positions, rng), "traffic": TrafficSensor(cfg, rng)}
    V = cfg.airframe.v_cruise
    to_target = math.atan2(18500 - sc.base[1], 30000 - sc.base[0])
    s = State3(float(sc.base[0]), float(sc.base[1]), V, to_target, 0.0, 0.0)
    log = {k: [] for k in ("t", "x", "y", "V", "psi", "phi", "fuel", "wx", "wy", "gust_u",
                           "gps", "air", "heading", "flow_t", "flow", "flow_true",
                           "lm_t", "lm", "cam_t", "cam", "leg", "ff")}
    legs = route(sc)
    leg, t = 0, 0.0
    orbit_turned, prev_psi = 0.0, s.psi
    lane_i = 0
    while leg < len(legs) and t < max_time:
        kind, pay = legs[leg]
        sweeping = kind == "sweep"
        if kind == "goto":
            wx, wy = pay
            want = math.atan2(wy - s.y, wx - s.x)
            phi_c = heading_hold_bank(s.psi, want)
            if math.hypot(wx - s.x, wy - s.y) < 400.0:
                leg += 1
                orbit_turned = 0.0
                continue
        elif kind == "sweep":                   # line-following along the lane
            lx, d, y_end = pay[lane_i]
            want = d * math.pi / 2 + d * math.atan((s.x - lx) / 500.0)
            phi_c = heading_hold_bank(s.psi, want, bank_max=45 * DEG)
            if d * (s.y - y_end) > 0:
                lane_i += 1
                if lane_i == len(pay):
                    leg += 1
                    lane_i = 0
                continue
        else:                                   # orbit: hold bank for the stated turns
            phi_c = pay[0]
            orbit_turned += abs(wrap(s.psi - prev_psi))
            if orbit_turned >= 2 * math.pi * pay[1]:
                leg += 1
                continue
        prev_psi = s.psi
        w = wind.at(s.psi)
        new, info = g.step(s, phi_c, V, w, dt)
        tr = Truth(t=t, x=s.x, y=s.y, V=s.V, psi=s.psi, phi=s.phi,
                   ground_velocity=info["ground_velocity"],
                   phi_dot=(new.phi - s.phi) / dt, psi_dot=info["psi_dot"],
                   V_dot=(new.V - s.V) / dt)
        gps = sens["gps"].read(tr)
        flow = sens["flow"].read(tr)
        lm = sens["landmark"].read(tr)
        cam = sens["camera"].read(tr, sweeping=sweeping)
        sens["ins"].read(tr)
        sens["traffic"].read(tr)
        for k, v in (("t", t), ("x", s.x), ("y", s.y), ("V", s.V), ("psi", s.psi),
                     ("phi", s.phi), ("fuel", s.fuel_burned), ("wx", w[0]), ("wy", w[1]),
                     ("gust_u", w[0] * math.cos(s.psi) + w[1] * math.sin(s.psi)
                      - (sc.wind_steady[0] * math.cos(s.psi) + sc.wind_steady[1] * math.sin(s.psi))),
                     ("gps", gps is not None), ("air", sens["air"].read(tr)),
                     ("heading", sens["heading"].read(tr)), ("leg", leg),
                     ("ff", info["fuel_flow"] * 3600.0)):
            log[k].append(v)
        if flow is not None:
            c, sn = math.cos(s.psi), math.sin(s.psi)
            vg = info["ground_velocity"]
            log["flow_t"].append(t)
            log["flow"].append(flow)
            log["flow_true"].append([c * vg[0] + sn * vg[1], -sn * vg[0] + c * vg[1]])
        if lm is not None:
            log["lm_t"].append(t)
            log["lm"].append(lm["position"] - [s.x, s.y])
        if cam is not None:
            log["cam_t"].append(t)
            log["cam"].append(cam["detect"])
        s, t = new, t + dt
    out = {k: np.array(v) for k, v in log.items()}
    out["meta"] = dict(scenario=sc, cfg=cfg, sigma=turb.sigma, L=turb.L, Vnom=turb.V, dt=dt,
                       completed=leg >= len(legs))
    return out


def figure(log, path=FIG):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    from scipy import signal

    m = log["meta"]
    sc, cfg = m["scenario"], m["cfg"]
    t = log["t"] / 60.0
    fig = plt.figure(figsize=(16, 8.6))
    gs = fig.add_gridspec(3, 3, width_ratios=[1.25, 1, 1], hspace=0.55, wspace=0.42,
                          left=0.04, right=0.98, top=0.95, bottom=0.07)

    ax = fig.add_subplot(gs[:, 0])
    ext = [0, sc.area / 1000, 0, sc.area / 1000]
    ax.imshow(sc.intel_prior, origin="lower", extent=ext, cmap="Greens", alpha=0.45, vmin=0, vmax=0.6)
    for z in sc.zones.jammed:
        ax.add_patch(Polygon(z.vertices / 1000, closed=True, fc="0.6", ec="0.3", alpha=0.35,
                             label="jammed zone (no GPS)"))
    for i, z in enumerate(sc.zones.threats):
        ax.add_patch(Circle(z.center / 1000, z.radius / 1000, fc="none", ec="crimson", lw=1.5,
                            ls="--", label="threat zone" if i == 0 else None))
    lms = np.array([lm.position for lm in sc.zones.landmarks]) / 1000
    ax.scatter(lms[:, 0], lms[:, 1], marker="^", s=70, c="navy", zorder=5, label="landmark")
    x, y, gps = log["x"] / 1000, log["y"] / 1000, log["gps"].astype(bool)
    ax.scatter(x[gps][::20], y[gps][::20], s=2, c="tab:blue", label="true track, GPS up")
    ax.scatter(x[~gps][::20], y[~gps][::20], s=2, c="tab:orange", label="true track, GPS jammed")
    ax.plot(*sc.base / 1000, "ks", ms=8, label="base")
    tp = sc.target_positions / 1000
    ax.scatter(tp[:, 0], tp[:, 1], marker="x", c="k", s=50, label="target (truth)")
    w = sc.wind_steady
    ax.annotate("", xy=(6 + w[0] / 4, 54 + w[1] / 4), xytext=(6, 54),
                arrowprops=dict(arrowstyle="->", lw=2))
    ax.text(6, 56.5, f"steady wind {np.hypot(*w):.0f} m/s", fontsize=8)
    ax.set_xlim(ext[:2]); ax.set_ylim(ext[2:]); ax.set_aspect("equal")
    ax.set_xlabel("east (km)"); ax.set_ylabel("north (km)")
    ax.set_title(f"Fixture '{sc.name}': scripted test pilot (reads truth; no agent yet)",
                 fontsize=10)
    ax.legend(loc="lower right", fontsize=7, framealpha=0.9)

    a = fig.add_subplot(gs[0, 1])
    a.plot(t, log["V"], lw=1, label="airspeed (m/s)")
    a2 = a.twinx()
    a2.plot(t, np.degrees(log["phi"]), c="tab:red", lw=1)
    a2.set_ylabel("bank (deg)", color="tab:red")
    a.set_ylabel("airspeed (m/s)"); a.set_xlabel("time (min)")
    a.set_title("Airspeed and bank (orbit, then sweep lanes)", fontsize=10)

    a = fig.add_subplot(gs[0, 2])
    a.plot(t, log["ff"], c="k", lw=1.0)
    a.set_xlabel("time (min)"); a.set_ylabel("fuel flow (kg/h)")
    a.set_title(f"Fuel flow: banked turns cost more\n(burned {log['fuel'][-1]:.0f} of "
                f"{sc.fuel_budget:.0f} kg budget)", fontsize=10)

    a = fig.add_subplot(gs[1, 1])
    f, S = signal.welch(log["gust_u"], fs=1 / m["dt"], nperseg=4096)
    th = 2 * np.pi * dryden_psd(m["sigma"], m["L"], m["Vnom"], "u", 2 * np.pi * f)
    a.loglog(f[1:], S[1:], lw=0.8, label="logged gust (this flight)")
    a.loglog(f[1:], th[1:], "k--", lw=1.2, label="MIL-F-8785C Dryden")
    a.set_xlim(1e-3, 1)
    a.set_xlabel("frequency (Hz)"); a.set_ylabel("PSD (m^2/s^2/Hz)")
    a.set_title("Longitudinal gust spectrum", fontsize=10)
    a.legend(fontsize=7)

    a = fig.add_subplot(gs[1, 2])
    a.fill_between(t, 0, log["gps"].astype(float), step="post", alpha=0.4, label="GPS")
    if len(log["flow_t"]):
        a.vlines(log["flow_t"] / 60, 1.15, 1.35, lw=0.4, color="tab:purple", label="optical flow")
    if len(log["lm_t"]):
        a.vlines(log["lm_t"] / 60, 1.45, 1.65, lw=0.8, color="navy", label="landmark fix")
    if len(log["cam_t"]):
        c = log["cam"].astype(bool)
        a.vlines(log["cam_t"][~c] / 60, 1.75, 1.95, lw=0.6, color="0.5", label="camera look: miss")
        a.vlines(log["cam_t"][c] / 60, 1.75, 1.95, lw=1.2, color="k", label="camera look: detect")
    a.set_yticks([]); a.set_ylim(0, 2.6); a.set_xlabel("time (min)")
    a.set_title("Which sensors reported, and when", fontsize=10)
    a.legend(fontsize=6, ncol=2, loc="upper left")

    a = fig.add_subplot(gs[2, 1])
    he = np.degrees(np.array([wrap(h - p) for h, p in zip(log["heading"], log["psi"])]))
    a.hist(he, bins=60, color="tab:blue", alpha=0.7)
    a.axvline(np.degrees(sc.heading_bias), c="k", ls="--",
              label=f"hidden bias b = {np.degrees(sc.heading_bias):.1f} deg")
    a.set_xlabel("heading reading minus true heading (deg)")
    a.set_title("Heading error: the bias the filter must find", fontsize=10)
    a.legend(fontsize=7)

    a = fig.add_subplot(gs[2, 2])
    ratio = log["air"] / log["V"] - 1
    a.hist(100 * ratio, bins=60, color="tab:orange", alpha=0.7)
    a.axvline(100 * sc.airspeed_scale, c="k", ls="--",
              label=f"hidden scale k = {100 * sc.airspeed_scale:.1f}%")
    a.set_xlabel("airspeed reading / true - 1 (%)")
    a.set_title("Airspeed error: the scale the filter must find", fontsize=10)
    a.legend(fontsize=7)

    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


if __name__ == "__main__":
    log = run()
    m = log["meta"]
    print(f"completed route: {m['completed']}  duration {log['t'][-1] / 60:.1f} min  "
          f"fuel {log['fuel'][-1]:.0f} kg of budget {m['scenario'].fuel_budget:.0f} kg")
    print(f"GPS available {100 * log['gps'].mean():.0f}% of steps; flow readings "
          f"{len(log['flow_t'])}; landmark fixes {len(log['lm_t'])}; camera looks "
          f"{len(log['cam_t'])} ({int(log['cam'].sum())} detect)")
    print("figure:", figure(log))
