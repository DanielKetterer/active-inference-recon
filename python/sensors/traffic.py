"""Traffic sensor: slant range, bearing and elevation (sec. 11 bl) to
intruders within 10 km and +/-110 deg of the nose, at 1 Hz. Detection probability falls linearly from
traffic_pd_near at zero range to traffic_pd_far at maximum range. Bearing is
relative to the true heading, counter-clockwise positive. Returns are
unlabeled: which intruder made which return is the tracker's problem (N8).
Elevation is from the horizontal, positive up; attitude is taken as known."""

import math

import numpy as np


def wrap(a):
    return math.pi - (math.pi - a) % (2 * math.pi)


class TrafficSensor:
    def __init__(self, cfg, rng):
        self.s, self.rng = cfg.sensors, rng
        self.next_t = 0.0

    def pd(self, r):
        s = self.s
        return s.traffic_pd_near + (s.traffic_pd_far - s.traffic_pd_near) * r / s.traffic_max_range

    def read(self, truth):
        if truth.t + 1e-9 < self.next_t:
            return None
        self.next_t = truth.t + 1.0 / self.s.traffic_rate
        out = []
        for iid, pos, _vel in truth.intruders:
            dx, dy, dz = pos[0] - truth.x, pos[1] - truth.y, pos[2] - truth.h
            r = math.sqrt(dx * dx + dy * dy + dz * dz)
            brg = wrap(math.atan2(dy, dx) - truth.psi)
            if r > self.s.traffic_max_range or abs(brg) > self.s.traffic_half_fov:
                continue
            if self.rng.random() >= self.pd(r):
                continue
            out.append({"range": r + self.rng.normal(0, self.s.traffic_range_std),
                        "bearing": wrap(brg + self.rng.normal(0, self.s.traffic_bearing_std)),
                        "elevation": math.atan2(dz, math.hypot(dx, dy))
                        + self.rng.normal(0, self.s.traffic_elevation_std)})
        return out
