"""GPS: position and ground velocity, outside jammed zones only."""

import numpy as np


class GPS:
    def __init__(self, cfg, zones, rng):
        self.s, self.zones, self.rng = cfg.sensors, zones, rng

    def available(self, truth):
        return self.zones.gps_available(truth.x, truth.y)

    def read(self, truth):
        if not self.available(truth):
            return None
        return {"position": truth.position + self.rng.normal(0, self.s.gps_pos_std, 2),
                "velocity": truth.ground_velocity + self.rng.normal(0, self.s.gps_vel_std, 2)}
