"""The measurements behind rulings be, bg and bh (model sec. 11; Dec 21 2026).

    python ../tools/n8_measurements.py climb    # altitude steps on the 6-DOF model (seconds)
    python ../tools/n8_measurements.py stake    # the planner's stake S over two missions (minutes)
    python ../tools/n8_measurements.py intent   # how long the tracker takes to settle on an intent (a minute)
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))
import numpy as np                                                      # noqa: E402

from config import Config, derived                                      # noqa: E402


def climb():
    from aircraft.autopilot import Autopilot, fly
    from aircraft.dynamics6dof import Dynamics6DOF
    from aircraft.guidance3dof import Guidance3DOF
    cfg = Config()
    af, g3, model = cfg.airframe, Guidance3DOF(cfg), Dynamics6DOF(cfg)
    light = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity
    P, V, h0 = derived(cfg)["power_available"][0], af.v_cruise, cfg.atmosphere.altitude
    hold = lambda f: (lambda t, x, a: {"phi": 0.0, "h": h0 + f(t), "V": V})
    pitch = lambda d: (lambda t, x, a: {"phi": 0.0, "theta": math.radians(d), "throttle": 1.0})
    cases = {"step +150": hold(lambda t: 150), "step +200": hold(lambda t: 200),
             "step -200": hold(lambda t: -200), "+200 every 10 s, three times":
             hold(lambda t: 200 * min(3, 1 + t // 10)), "pitch 8 deg, full power": pitch(8)}
    for m in (light, af.mass_mtow):
        rate = (P - float(g3.power_required(V, 0.0, m))) / (m * 9.80665)
        print(f"mass {m:.0f} kg: climb at constant airspeed {rate:.2f} m/s, "
              f"v_min {float(g3.v_min(0.0, m)):.1f} m/s")
        model.mass0 = m
        trim = model.trim_level(V, m, h0)["x"]
        for name, cmd in cases.items():
            ap = Autopilot(model)
            ap.n = 0
            _, H = fly(model, ap, trim, cmd, 60, every=10)
            t, h, Va = H["t"], -H["x"][:, 0, 2] - h0, H["Va"][:, 0]
            at = lambda T: h[np.searchsorted(t, T - 1e-6)]
            past = np.abs(h) >= 150
            print(f"  {name:30s} height at 10, 20, 30 s {at(10):5.0f} {at(20):5.0f} {at(30):5.0f}"
                  f"   past 150 m at {t[np.argmax(past)] if past.any() else float('nan'):5.1f} s"
                  f"   airspeed {Va[t <= 30].min():5.1f} to {Va[t <= 30].max():5.1f}")
    x0 = np.repeat(trim, 200, axis=0)
    ap, t0 = Autopilot(model), time.time()
    ap.n = 0
    fly(model, ap, x0, hold(lambda t: 0), 10, every=1000)
    print(f"200 segments of 10 s in one batch: {time.time() - t0:.2f} s")


def stake():
    import mission.planner as P
    from sim.mission import fly_mission
    from world.scenario import generate_crossing
    log, rates = [], P.Planner.rates

    def logged(self, *a, **k):
        out = rates(self, *a, **k)
        log.append(out["full"]["stake"])
        return out
    P.Planner.rates = logged
    cfg = Config()
    for seed in (1001, 1002):
        log.clear()
        sc = generate_crossing(seed, cfg, across=20000.0, wind_speed=20.0, flow_dropout=0.2)
        o = fly_mission(sc, mode="full", seed=seed, cfg=cfg, decide="sample", max_time=5400.0)
        t = [d["t"] / 60 for d in o["decisions"]]
        print(seed, o["outcome"], "minute: S (nats)",
              ", ".join(f"{a:.0f}: {s:.1f}" for a, s in list(zip(t, log))[::max(1, len(t) // 10)]))


def intent():
    """An intruder holding one intent at 90 m/s (10 m/s climb), sensor noise as
    configured, observer still. Time until that intent's probability first
    reaches 0.9, 100 seeds."""
    from estimation.traffic_imm import MODES, TrafficIMM, to_position
    cfg = Config()
    s, w = cfg.sensors, cfg.traffic.turn_rate
    for km in (2, 4, 8):
        for mode, name in enumerate(MODES):
            hit = np.full(100, np.inf)
            for seed in range(100):
                g = np.random.default_rng(seed)
                psi, pos, f = g.uniform(-3, 3), np.array([km * 1000.0, 0, 0]), None
                for k in range(601):
                    if k % 10 == 0:
                        r, n = np.linalg.norm(pos), g.normal(size=3)
                        z = to_position(cfg, {
                            "range": r + n[0] * s.traffic_range_std,
                            "bearing": math.atan2(pos[1], pos[0]) + n[1] * s.traffic_bearing_std,
                            "elevation": math.asin(pos[2] / r) + n[2] * s.traffic_elevation_std},
                            np.zeros(3), 0.0)
                        if f is None:
                            f = TrafficIMM(*z, cfg=cfg)
                        else:
                            f.predict(1.0)
                            f.update(*z)
                        if f.mu[mode] >= 0.9:
                            hit[seed] = k / 10
                            break
                    psi += 0.1 * (w, -w)[mode - 1] if mode in (1, 2) else 0.0
                    pos = pos + 0.1 * np.array([90 * math.cos(psi), 90 * math.sin(psi),
                                                10.0 * (mode == 3)])
            print(f"{km} km {name:9s} settled within 30 s {np.mean(hit <= 30):4.0%}, within 60 s "
                  f"{np.mean(hit <= 60):4.0%}, median {np.median(hit):.1f} s")


if __name__ == "__main__":
    {"climb": climb, "intent": intent, "stake": stake}[sys.argv[1]]()
