"""N9: short encounters on the 6-DOF aircraft. Truth, sensor noise and gusts live
here; the agent gets returns and its own state (spec rule 5).

    python -m sim.reflex_flight SEED ONSET AGENT        # one encounter, printed

The tactical level is N8's full agent. It commands bank, airspeed and height
through the N7 autopilot. The reflex runs at reflex.rate and, while engaged, flies
its maneuver instead.
"""

import math
import time

import numpy as np

from aircraft.autopilot import Autopilot, from_3dof
from aircraft.dynamics6dof import IDX, Dynamics6DOF, euler, quat_from_euler, to_world
from aircraft.guidance_height import HeightState
from aircraft.maneuvers import command_fn
from config import Config, G0
from reflex.conflict import inside
from reflex.controller import ConflictReflex
from sensors import Truth
from sensors.traffic import TrafficSensor
from tactical.agent import TacticalAgent
from tactical.planner import CONTINUE, Reference
from world.gust3d import BatchDryden
from world.hazards import conflict_event
from world.traffic import separation_lost


class Aircraft:
    """The N7 model and autopilot, flown one step at a time."""

    def __init__(self, cfg, mass, V, h, psi=0.0, seed=0, gusts="moderate", trim=None):
        self.cfg, self.model = cfg, Dynamics6DOF(cfg)
        self.model.mass0 = mass
        self.ap = Autopilot(self.model, Va=trim and V, mass=trim and mass)
        self.x = self.model.trim_level(V, mass, h)["x"].copy()
        self.x[:, IDX["quat"]] = _turned(self.x[:, IDX["quat"]], psi)
        self.dt = cfg.sim.dt_6dof
        self.gusts = BatchDryden(1, cfg, intensity=gusts, V=V, dt=self.dt,
                                 rng=np.random.default_rng([seed, 9401]))
        self.wind = np.zeros((1, 3))                       # NED
        self.gust = self.gusts.step()
        self.fm = self.model.forces_moments(self.x, self.wind, self.gust)
        self.ap.reset(self.x, self.fm[2])
        self.look()

    def look(self):
        x, aux = self.x, self.fm[2]
        ex, ny, h, _ = to_world(x)
        v = aux["R"][0] @ x[0, IDX["vel"]]                 # NED
        phi = float(euler(x[:, IDX["quat"]])[0][0])
        self.pos = np.array([ex[0], ny[0], h[0]])
        self.vel = np.array([v[1], v[0], -v[2]])           # world
        self.psi = math.atan2(self.vel[1], self.vel[0])    # ground track
        self.V, self.phi, self.climb = float(aux["Va"][0]), -phi, float(-v[2])
        self.mass, self.fuel = float(aux["mass"][0]), float(x[0, 17])
        self.turn = G0 * math.tan(self.phi) / self.V

    def step(self, cmd, wind=None):
        """One autopilot and dynamics step on an autopilot command dict."""
        u = self.ap.command(self.x, self.fm[2], cmd, self.dt)
        self.x, _ = self.model.step(self.x, u, self.wind, self.gust, self.dt, fm=self.fm)
        if wind is not None:
            w = wind(self.x)
            self.wind = np.array([[w[1], w[0], -w[2]]])
        self.gust = self.gusts.step()
        self.fm = self.model.forces_moments(self.x, self.wind, self.gust)
        self.look()

    def height_state(self):
        """What the tactical level is told: the 3-DOF state with height."""
        return HeightState(self.pos[0], self.pos[1], self.V, self.psi, self.phi, self.fuel,
                           h=self.pos[2], gamma=math.asin(max(-1.0, min(1.0, self.climb / self.V))))

    def begin(self, name):
        """The command function of one maneuver, from the state it starts in. Speed
        spent on a climb is won back: the airspeed asked for is never under cruise."""
        return command_fn(name, self.ap, {"phi": np.zeros(1), "h": self.pos[2:3].copy(),
                                          "V": np.array([max(self.V, self.cfg.airframe.v_cruise)])})


def _turned(quat, psi):
    """The level-trim attitude, turned to world heading psi."""
    phi, theta, _ = euler(quat)
    return quat_from_euler(phi, theta, np.full(len(quat), math.pi / 2 - psi))


def fly_conflict(event, agent="full", cfg=None, *, theta=None, detect_range=None, tactical="full",
                 duration=None, gusts=None, log=False, grid=None):
    """One conflict event. agent: a reflex agent (reflex.controller.AGENTS)."""
    cfg = cfg or Config()
    duration = event.entry + 20.0 if duration is None else duration
    r, tc, V, h0 = cfg.reflex, cfg.tactical, cfg.airframe.v_cruise, cfg.atmosphere.altitude
    mass = cfg.airframe.mass_mtow - cfg.propulsion.closure_mass_fraction * cfg.airframe.fuel_capacity
    ac = Aircraft(cfg, mass, V, h0, seed=event.seed, gusts=gusts or cfg.scenario.turbulence)
    ref = Reference(0.0, 0.0, 0.0, h0, V)
    top = TacticalAgent(tactical, ref, cfg, event.seed)
    reflex = ConflictReflex(agent, cfg, event.seed, theta, detect_range, grid)
    intruder = event.intruder(cfg, h0)
    dt, t0 = ac.dt, time.time()
    fast, slow, sweep = round(1 / r.rate / dt), round(cfg.sim.dt_3dof / dt), round(1 / cfg.sensors.traffic_rate / dt)
    out = dict(seed=event.seed, onset=event.onset, hazard=event.hazard, agent=agent,
               breach=False, nmac=False, lost=False, entry=None, clear=None, peak_p=0.0, low_V=V, blind=0.0)
    idle = float(ac.fm[2]["fuel_flow"][0])                # level cruise, kg/s
    closest, off2, away, rows, man, cmd, flying = math.inf, 0.0, 0.0, [], None, None, None
    for k in range(round(duration / dt)):
        t = k * dt
        if k % sweep == 0:
            sensor = TrafficSensor(cfg, np.random.default_rng([event.seed, 9402, k]))
            got = sensor.read(Truth(t=t, x=ac.pos[0], y=ac.pos[1], V=ac.V, psi=ac.psi, phi=ac.phi,
                                    ground_velocity=np.zeros(2), h=ac.pos[2],
                                    intruders=[(0, intruder.pos.copy(), intruder.velocity)]
                                    if t + 1e-9 >= event.seen_from else [])) or []
            top.observe(t, got, ac.height_state())
            reflex.observe(t, got, top.tracks)
        if k % slow == 0 and man is None:
            c = top.act(t, ac.height_state())
            cmd = from_3dof(*c)
        if k % fast == 0:
            name = reflex.act(t, dict(pos=ac.pos, psi=ac.psi, V=ac.V, mass=ac.mass, bank=-ac.phi, turn=ac.turn,
                                      climb=ac.climb, level=float(c[2])))
            now_flying = name, len(reflex.switch.events) and len(reflex.switch.events[-1]["then"])
            if name and now_flying != flying:
                man = ac.begin(name)
            elif not name and man is not None:
                man = None
                top.prim, top.turning, top.next_t = CONTINUE, 0, t     # replan from here, now
                c = top.act(t, ac.height_state())
                cmd = from_3dof(*c)
            flying = now_flying
            out["peak_p"] = max(out["peak_p"], reflex.p)
            intruder.step(fast * dt)
            rel = intruder.pos - ac.pos
            now = bool(inside(cfg, rel))
            if now and out["entry"] is None:
                out["entry"] = t
            out["breach"] |= now
            out["nmac"] |= bool(inside(cfg, rel, r.nmac_horizontal, r.nmac_vertical))
            out["lost"] |= bool(separation_lost(cfg, rel))
            closest = min(closest, max(math.hypot(rel[0], rel[1]) / r.sep_horizontal,
                                       abs(rel[2]) / r.sep_vertical))
            out["low_V"] = min(out["low_V"], ac.V)
            off2 += (ac.pos[1] ** 2 + (ac.pos[2] - h0) ** 2) * fast * dt
            away += ((ac.pos[1] / tc.path_allowance) ** 2 + ((ac.pos[2] - h0) / tc.height_allowance) ** 2) * fast * dt
            if reflex.switch.flying and abs(ac.phi) > cfg.sensors.flow_max_bank:
                out["blind"] += fast * dt                 # no optical flow at this bank
            if log and k % slow == 0:
                rows.append(dict(t=t, own=ac.pos.copy(), other=intruder.pos.copy(), V=ac.V, phi=ac.phi,
                                 p=reflex.p, pi=reflex.switch.pi, flying=reflex.switch.flying, prim=top.prim,
                                 detected=reflex.detected,
                                 mu=next((f.mu.copy() for f in top.tracks.live.values()), None)))
        ac.step(from_3dof(0.0, V, h0) if cmd is None else (man(t, ac.x, ac.fm[2]) if man else cmd))
    if reflex.switch.flying:
        reflex.switch.release(duration)
    out.update(closest=closest, deviation=math.sqrt(off2 / duration), events=reflex.switch.events,
               fuel=ac.fuel, cost=away / (tc.segment * tc.horizon)
               + tc.fuel_price * max(ac.fuel - idle * duration, 0.0), wall=time.time() - t0)
    if log:
        out["log"] = rows
    return out


if __name__ == "__main__":
    import sys
    print(fly_conflict(conflict_event(int(sys.argv[1]), float(sys.argv[2])), sys.argv[3]))
