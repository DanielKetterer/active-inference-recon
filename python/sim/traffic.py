"""N8: traffic in a mission (truth side). Moves the intruders, makes the sensor's
returns, checks separation, and passes the tactical level's commands on."""

import math

import numpy as np

from aircraft.guidance_height import GuidanceWithHeight, HeightState, InfeasibleFlight
from config import Config
from estimation.nav_ekf import IK
from sensors.traffic import TrafficSensor
from tactical.link import MissionTactical
from world.traffic import TrafficField, separation_lost


class MissionTraffic:
    def __init__(self, sc, cfg=None, seed=0, link=True, mode="full", field=None):
        self.cfg = cfg or Config()
        self.seed, self.link, self.mode = seed, link, mode
        self.field = field or TrafficField(seed, sc.area, self.cfg)
        self.g = GuidanceWithHeight(self.cfg)
        self.level, self.lost, self.met_lost, self.refused, self.k = None, 0, set(), 0, 0
        self.track = []                                   # (t, x, y, h, engaged), each second
        self.engaged, self.flown = None, []               # true states while engaged, for the audit

    def start(self, agent, s):
        """Attach to a mission agent; returns the state with height."""
        self.level = MissionTactical(agent, self.cfg, self.seed, self.link, self.mode)
        return HeightState(s.x, s.y, s.V, s.psi, s.phi, s.fuel_burned, h=self.cfg.atmosphere.altitude)

    def command(self, t, dt, s, truth, phi_c, V_cmd):
        """One tick: traffic moves, the sensor sweeps once a second, and the
        tactical level answers with (bank, measured airspeed, height)."""
        self.field.step(dt, t, s.x, s.y, s.psi, s.h)
        own = self.level.own(s)
        if self.k % round(1.0 / self.cfg.sensors.traffic_rate / dt) == 0:
            truth.h, truth.intruders = s.h, self.field.truth()
            sensor = TrafficSensor(self.cfg, np.random.default_rng([self.seed, 9002, self.k]))
            self.level.observe(t, sensor.read(truth) or [], own)
            self.track.append((t, s.x, s.y, s.h, self.level.path is not None))
        self.k += 1
        for i, a in self.field.live.items():
            if i not in self.met_lost and separation_lost(self.cfg, a.pos - (s.x, s.y, s.h)):
                self.met_lost.add(i)
        cmd = self.level.act(t, dt, own)
        self.engaged = self.level.ref if cmd is not None else None
        if cmd is None:
            return phi_c, V_cmd, self.cfg.atmosphere.altitude
        return cmd[0], cmd[1] * (1.0 + self.level.mission.ekf.m[IK]), cmd[2]

    def step(self, s, phi, V, h, w, dt):
        try:
            new, info = self.g.step(s, phi, V, w, dt, h_c=h)
        except InfeasibleFlight:
            # the envelope wins over the plan: wings level at cruise this tick
            self.refused += 1
            new, info = self.g.step(s, 0.0, self.cfg.airframe.v_cruise, w, dt, h_c=h)
        if self.engaged is not None:
            self.flown.append((len(self.level.log), s, info["n"], self.engaged))
        return new, info
