"""N4: a mission flown by the agent. Truth, wind and sensors live here; the
agent receives `Scenario.known()` and sensor outputs only.

The plant's airspeed hold closes on its own air-data sensor, so the true
airspeed is V_cmd / (1 + k): the agent never commands true airspeed.

Truth is used only for the sensors, for scoring (threat dwell, position
error, targets) and for the replay's truth layer (spec rule 5).
"""

import math

import numpy as np

from config import Config
from aircraft.guidance3dof import Guidance3DOF, State3
from world.wind import DrydenTurbulence, Wind
from sensors import Truth
from sensors.gps import GPS
from sensors.air_data import AirData
from sensors.heading import Heading
from sensors.optical_flow import OpticalFlow
from sensors.landmark import LandmarkFix
from sensors.camera import Camera
from estimation.nav_ekf import wind_world
from mission.agent import MissionAgent


def fly_mission(sc, mode="full", seed=0, cfg=None, dt=0.1, decide="sample",
                max_time=8 * 3600.0, stop=None, log_every=1.0, turbulence=True,
                agent_seed=None, agent=None, recorder=None, traffic=None):
    """Fly one mission. stop(t, truth_state, agent) -> True ends the run
    early (fixture protocols). recorder(t, truth_state, true_wind) is called
    once per tick for the replay's truth layer; it only reads
    (interface/replay.py). traffic: a sim.traffic.MissionTraffic puts intruders
    on the way and the tactical level in the loop (N8). Returns a dict of logs."""
    cfg = cfg or Config()
    rng = np.random.default_rng(seed)
    g = Guidance3DOF(cfg)
    turb = DrydenTurbulence(cfg, sc.turbulence, dt=dt,
                            rng=np.random.default_rng(seed + 10_000)) if turbulence else None
    wind = Wind(sc.wind_steady, turb)
    gps = GPS(cfg, sc.zones, rng)
    air = AirData(cfg, sc.airspeed_scale, rng)
    hdg = Heading(cfg, sc.heading_bias, rng)
    flow = OpticalFlow(cfg, rng, dropout=sc.flow_dropout)
    lmk = LandmarkFix(cfg, sc.zones, rng)
    cam = Camera(cfg, sc.target_positions, rng)
    if agent is None:
        agent = MissionAgent(sc.known(), cfg, mode=mode, decide=decide,
                             seed=seed if agent_seed is None else agent_seed)

    V_true = cfg.airframe.v_cruise / (1.0 + sc.airspeed_scale)
    s = State3(float(sc.base[0]), float(sc.base[1]), V_true, math.pi / 2, 0.0, 0.0)
    if traffic is not None:
        s = traffic.start(agent, s)
    gps_period = 1.0 / cfg.sensors.gps_rate
    next_gps = 0.0
    rows = {k: [] for k in ("t", "x", "y", "psi", "m", "P", "gps_up", "in_threat",
                            "prim", "fuel", "wind_hat", "wind_P")}
    threat_dwell, t, next_log = 0.0, 0.0, 0.0
    outcome = "time"
    cam_on = False
    while t < max_time:
        w = wind.at(s.psi)
        if recorder is not None:
            recorder(t, s, w)
        tr = Truth(t=t, x=s.x, y=s.y, V=s.V, psi=s.psi, phi=s.phi,
                   ground_velocity=np.array([s.V * math.cos(s.psi) + w[0],
                                             s.V * math.sin(s.psi) + w[1]]))
        obs = {"air": air.read(tr), "heading": hdg.read(tr), "fuel": s.fuel_burned}
        if t + 1e-9 >= next_gps:
            next_gps = t + gps_period
            obs["gps"] = gps.read(tr)
        obs["flow"] = flow.read(tr)
        obs["landmark"] = lmk.read(tr)
        obs["camera"] = cam.read(tr, sweeping=cam_on)
        agent.observe(t, obs)
        phi_c, V_cmd, cam_on = agent.command(dt)
        if agent.done:
            outcome = "returned"
            break
        if s.fuel_burned >= sc.fuel_budget:
            outcome = "fuel_exhausted"
            break
        if stop is not None and stop(t, s, agent):
            outcome = "stopped"
            break
        inside = sc.zones.in_threat(s.x, s.y)
        if inside:
            threat_dwell += dt
        if t + 1e-9 >= next_log:
            next_log = t + log_every
            agent.ekf.predict_to(t)
            wh, wP = wind_world(agent.ekf.m, agent.ekf.P)
            rows["t"].append(t)
            rows["x"].append(s.x)
            rows["y"].append(s.y)
            rows["psi"].append(s.psi)
            rows["m"].append(agent.ekf.m.copy())
            rows["P"].append(agent.ekf.P.copy())
            rows["gps_up"].append(sc.zones.gps_available(s.x, s.y))
            rows["in_threat"].append(inside)
            rows["prim"].append(agent.prim.kind if agent.prim is not None else -1)
            rows["fuel"].append(s.fuel_burned)
            rows["wind_hat"].append(wh)
            rows["wind_P"].append(wP)
        if traffic is None:
            s, _ = g.step(s, phi_c, V_cmd / (1.0 + sc.airspeed_scale), w, dt)
        else:
            phi_c, V_cmd, h_c = traffic.command(t, dt, s, tr, phi_c, V_cmd)
            s, _ = traffic.step(s, phi_c, V_cmd / (1.0 + sc.airspeed_scale), h_c, w, dt)
        t += dt
    if traffic is not None:
        traffic.level.finish(t, traffic.level.own(s))
    out = {k: np.array(v) for k, v in rows.items()}
    out.update(agent=agent, decisions=agent.decisions, looks=agent.looks,
               threat_dwell=threat_dwell, outcome=outcome, t_end=t, scenario=sc,
               mode=mode, fuel_end=s.fuel_burned,
               search_map=agent.smap, true_targets_detected=sorted(cam.true_hits),
               n_targets=len(sc.target_positions))
    return out
