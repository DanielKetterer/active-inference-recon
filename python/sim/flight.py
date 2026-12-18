"""Flight harness: truth, wind, sensors and (optionally) the navigation
filter, flown along scripted legs by a test pilot.

The test pilot steers by the TRUE state. That is a harness convenience for
N1 to N3 tests and demos, before the mission agent exists (N4). The filter
sees only sensor outputs.

Legs:
    ("goto", (x, y))
    ("orbit", (bank, turns))
    ("lanes", [(x_line, +1 north / -1 south, y_end), ...])
    ("straight", seconds)
"""

import math

import numpy as np

from config import Config, DEG
from aircraft.guidance3dof import Guidance3DOF, State3, wrap, heading_hold_bank
from world.wind import DrydenTurbulence, Wind
from sensors import Truth
from sensors.gps import GPS
from sensors.air_data import AirData
from sensors.heading import Heading
from sensors.optical_flow import OpticalFlow
from sensors.landmark import LandmarkFix
from sensors.camera import Camera
from estimation.nav_ekf import NavEKF
from estimation.search_map import SearchMap

ALL = ("gps", "flow", "landmark", "camera")


def fly(sc, legs, seed=0, cfg=None, dt=0.1, heading0=None, use=ALL, flow_dropout=None,
        turbulence=True, max_time=6 * 3600.0, log_every=1.0, on_step=None, search=False):
    cfg = cfg or Config()
    rng = np.random.default_rng(seed)
    g = Guidance3DOF(cfg)
    turb = DrydenTurbulence(cfg, sc.turbulence, dt=dt,
                            rng=np.random.default_rng(seed + 10_000)) if turbulence else None
    wind = Wind(sc.wind_steady, turb)
    gps = GPS(cfg, sc.zones, rng)
    air = AirData(cfg, sc.airspeed_scale, rng)
    hdg = Heading(cfg, sc.heading_bias, rng)
    flow = OpticalFlow(cfg, rng, dropout=flow_dropout)
    lmk = LandmarkFix(cfg, sc.zones, rng)
    cam = Camera(cfg, sc.target_positions, rng)

    V = cfg.airframe.v_cruise
    if heading0 is None:
        first = next((p for k, p in legs if k == "goto"), (sc.base[0], sc.base[1] + 1.0))
        heading0 = math.atan2(first[1] - sc.base[1], first[0] - sc.base[0])
    s = State3(float(sc.base[0]), float(sc.base[1]), V, heading0, 0.0, 0.0)
    ekf = NavEKF(gps.read(Truth(0, s.x, s.y, V, s.psi, 0.0, np.zeros(2)))["position"]
                 if gps.available(Truth(0, s.x, s.y, V, s.psi, 0.0, np.zeros(2)))
                 else sc.base, cfg=cfg)
    gps_period = 1.0 / cfg.sensors.gps_rate
    next_gps = 0.0
    next_gps_vel = 0.0
    truth_w = np.asarray(sc.wind_steady, float)
    from estimation.nav_ekf import to_heading_frame

    def x_true(st, gust):
        """Truth in the filter's coordinates: wind and gust in the heading
        sensor's frame (w' = R(b) w), see estimation/nav_ekf.py."""
        wh = to_heading_frame(sc.heading_bias, truth_w)
        gh = to_heading_frame(sc.heading_bias, gust)
        return np.array([st.x, st.y, wh[0], wh[1], sc.heading_bias, sc.airspeed_scale,
                         gh[0], gh[1]])

    rows = {k: [] for k in ("t", "x_true", "m", "P", "gps_up", "phi", "leg")}
    cam_reports = []                       # (t, detect, m_xy, P_xy, true_xy)
    smap = SearchMap(sc.intel_prior, sc.cell, cfg) if search else None
    looks = []                             # per-look search records (N3)
    leg, lane_i, turned, prev_psi = 0, 0, 0.0, s.psi
    t, next_log, straight_until = 0.0, 0.0, None
    while leg < len(legs) and t < max_time:
        kind, pay = legs[leg]
        # ---------------- pilot (truth-steered harness)
        if kind == "goto":
            want = math.atan2(pay[1] - s.y, pay[0] - s.x)
            phi_c = heading_hold_bank(s.psi, want)
            if math.hypot(pay[0] - s.x, pay[1] - s.y) < 400.0:
                leg, turned = leg + 1, 0.0
                continue
        elif kind == "orbit":
            phi_c = pay[0]
            turned += abs(wrap(s.psi - prev_psi))
            if turned >= 2 * math.pi * pay[1]:
                leg, turned = leg + 1, 0.0
                continue
        elif kind == "lanes":
            lx, d, y_end = pay[lane_i]
            want = d * math.pi / 2 + d * math.atan((s.x - lx) / 500.0)
            phi_c = heading_hold_bank(s.psi, want, bank_max=45 * DEG)
            if d * (s.y - y_end) > 0:
                lane_i += 1
                if lane_i == len(pay):
                    leg, lane_i = leg + 1, 0
                continue
        elif kind == "straight":
            if straight_until is None:
                straight_until = t + pay
            phi_c = heading_hold_bank(s.psi, s.psi)
            if t >= straight_until:
                leg, straight_until = leg + 1, None
                continue
        else:
            raise ValueError(kind)
        prev_psi = s.psi

        # ---------------- truth at t
        w = wind.at(s.psi)
        new, info = g.step(s, phi_c, V, w, dt)
        tr = Truth(t=t, x=s.x, y=s.y, V=s.V, psi=s.psi, phi=s.phi,
                   ground_velocity=info["ground_velocity"], psi_dot=info["psi_dot"])
        Vm, pm = air.read(tr), hdg.read(tr)

        # ---------------- measurements at t (predict up to t, then update)
        if "gps" in use and t + 1e-9 >= next_gps:
            next_gps = t + gps_period
            r = gps.read(tr)
            if r is not None:
                ekf.update(t, r["position"], "gps_pos", Vm, pm)
                if t + 1e-9 >= next_gps_vel:
                    next_gps_vel = t + cfg.nav.gps_vel_interval
                    ekf.update(t, r["velocity"], "gps_vel", Vm, pm)
        if "flow" in use:
            r = flow.read(tr)
            if r is not None:
                ekf.update(t, r, "flow", Vm, pm)
        if "landmark" in use:
            r = lmk.read(tr)
            if r is not None:
                ekf.update(t, r["position"], "landmark", Vm, pm)
        if "camera" in use and kind == "lanes":
            r = cam.read(tr)
            if r is not None:
                ekf.predict_to(t)
                cam_reports.append((t, r["detect"], ekf.m[:2].copy(), ekf.P[:2, :2].copy(),
                                    np.array([s.x, s.y])))
                if smap is not None:
                    rec = smap.update(r["detect"], ekf.m[:2], ekf.P[:2, :2])
                    rec.update(t=t, m=ekf.m[:2].copy(), P=ekf.P[:2, :2].copy(),
                               true=np.array([s.x, s.y]), entropy=smap.entropy(),
                               cell_probs=smap.cell_probs())
                    looks.append(rec)
        if t + 1e-9 >= ekf.t + cfg.nav.predict_dt:
            ekf.predict_to(t)
        ekf.add_inputs(Vm, pm)

        if t + 1e-9 >= next_log:
            next_log = t + log_every
            ekf.predict_to(t)
            rows["t"].append(t)
            rows["x_true"].append(x_true(s, w - truth_w))
            rows["m"].append(ekf.m.copy())
            rows["P"].append(ekf.P.copy())
            rows["gps_up"].append(sc.zones.gps_available(s.x, s.y))
            rows["phi"].append(s.phi)
            rows["leg"].append(leg)
        if on_step is not None:
            on_step(t, s, ekf)
        s, t = new, t + dt
    out = {k: np.array(v) for k, v in rows.items()}
    out["fe"] = ekf.log
    out["cam"] = cam_reports
    out["looks"] = looks
    out["search_map"] = smap
    out["completed"] = leg >= len(legs)
    out["scenario"] = sc
    return out


def nees(run, states=slice(0, 6)):
    """NEES over the spec's six navigation states (their marginal) by
    default; pass slice(0, 8) to include the gust states."""
    e = (run["x_true"] - run["m"])[:, states]
    P = run["P"][:, states, states]
    return np.einsum("ti,tij,tj->t", e, np.linalg.inv(P), e)
