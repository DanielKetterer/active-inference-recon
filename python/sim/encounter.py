"""N8: one encounter, flown. Truth, sensor noise and gusts live here; the
agent sees returns and its own state (spec rule 5).

    python -m sim.encounter SEED MODE        # one encounter, printed
"""

import math
import time

import numpy as np

from aircraft.guidance_height import GuidanceWithHeight, HeightState, InfeasibleFlight
from config import Config
from sensors import Truth
from sensors.traffic import TrafficSensor
from tactical.agent import TacticalAgent
from tactical.planner import CONTINUE, Reference, command, drag_fuel, in_view
from world.traffic import Intruder, encounter, encounter_group, separation_lost
from world.wind import DrydenTurbulence, Wind


def fly(intruders, mode, cfg=None, seed=0, duration=None, gusts=True, log=False, agent=None, recorder=None):
    """Fly the aircraft along +x past one intruder or a list of them. `seed` sets the sensor's
    noise and the gusts, the same for every mode. recorder: called once per tick
    (interface/replay_traffic.py). Returns a dict of outcomes."""
    cfg = cfg or Config()
    tc, dt = cfg.tactical, cfg.sim.dt_3dof
    intruders = [intruders] if isinstance(intruders, Intruder) else list(intruders)
    intruder = intruders[0]                            # the one the log follows
    V, h0 = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    g = GuidanceWithHeight(cfg)
    ref = Reference(0.0, 0.0, 0.0, h0, V)
    s = HeightState(0.0, 0.0, V, 0.0, 0.0, h=h0)
    # which returns exist depends on where the aircraft is, so noise is drawn
    # per second from its own stream: arms stay paired after they part
    wind = Wind(np.zeros(2), DrydenTurbulence(cfg, dt=dt, rng=np.random.default_rng([seed, 9001]))
                if gusts else None)
    agent = agent or TacticalAgent(mode, ref, cfg, seed)
    T = cfg.encounters.duration if duration is None else duration
    lost, refused, closest, off2, fuel, rows, t0 = False, 0, math.inf, 0.0, 0.0, [], time.time()
    n = round(T / dt)
    per = round(1.0 / cfg.sensors.traffic_rate / dt)
    for k in range(n):
        t = k * dt
        if k % per == 0:
            sensor = TrafficSensor(cfg, np.random.default_rng([seed, 9002, k]))
            got = sensor.read(Truth(t=t, x=s.x, y=s.y, V=s.V, psi=s.psi, phi=s.phi,
                                    ground_velocity=np.zeros(2), h=s.h,
                                    intruders=[(i, a.pos.copy(), a.velocity) for i, a in enumerate(intruders)]))
            agent.observe(t, got or [], s)
        cmd = agent.act(t, s)
        if log and k % per == 0:
            d = intruder.pos - (s.x, s.y, s.h)
            f = next(iter(agent.tracks.live.values()), None)
            rows.append(dict(t=t, own=(s.x, s.y, s.h, s.psi), intruder=tuple(intruder.pos),
                             intent=intruder.intent, prim=agent.prim,
                             seen=bool(in_view(cfg, d[0], d[1], d[2], s.psi)),
                             mu=None if f is None else f.mu.copy()))
        w = wind.at(s.psi)
        if recorder is not None:
            recorder(t, s, w, intruders, agent)
        try:
            new, info = g.step(s, cmd[0], cmd[1], w, dt, h_c=cmd[2])
        except InfeasibleFlight:
            # the envelope wins over the plan: fly the path this tick
            refused += 1
            cmd = command(CONTINUE, s, ref, cfg)
            new, info = g.step(s, cmd[0], cmd[1], w, dt, h_c=cmd[2])
        fuel += dt * drag_fuel(g, s, info["n"])
        s = new
        for a in intruders:
            a.step(dt)
            rel = a.pos - (s.x, s.y, s.h)
            lost |= bool(separation_lost(cfg, rel))
            # 1 on the edge of the lost-separation cylinder, less inside
            closest = min(closest, max(math.hypot(rel[0], rel[1]) / tc.sep_horizontal,
                                       abs(rel[2]) / tc.sep_vertical))
        along, cross = ref.offsets(s.x, s.y)
        off2 += (cross ** 2 + (s.h - h0) ** 2) * dt
    left = max(V * T - ref.offsets(s.x, s.y)[0], 0.0)
    ff = g.fuel_flow(V, 0.0, g.mass(s))
    out = dict(mode=mode, seed=seed, lost=lost, closest=closest, deviation=math.sqrt(off2 / T),
               extra_fuel=fuel + ff * left / V - ff * T, refused=refused, wall=time.time() - t0)
    if log:
        out["log"] = rows
    return out


def fly_member(seed, mode, cfg=None, ordinary=False, alone=False, **kw):
    """One member of the scored encounter set (ck), of the ordinary set, or,
    alone, of the one-intruder set (bx)."""
    cfg = cfg or Config()
    group = [encounter(seed, cfg, ordinary=ordinary)] if ordinary or alone else encounter_group(seed, cfg)
    r = fly([e.intruder(cfg) for e in group], mode, cfg, seed, **kw)
    return dict(r, forced=group[0].forced, loss_share=group[0].loss_share, ordinary=ordinary,
                intruders=len(group))


if __name__ == "__main__":
    import sys
    print(fly_member(int(sys.argv[1]), sys.argv[2]))
