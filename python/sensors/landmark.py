"""Landmark fix: position with 30 m noise when within 2 km of a known
landmark, at most every landmark_interval s. Reports which landmark."""

import numpy as np


class LandmarkFix:
    def __init__(self, cfg, zones, rng):
        self.s, self.zones, self.rng = cfg.sensors, zones, rng
        self.next_t = 0.0

    def read(self, truth):
        if truth.t + 1e-9 < self.next_t:
            return None
        near = self.zones.landmarks_within(truth.x, truth.y, self.s.landmark_range)
        if not near:
            return None
        self.next_t = truth.t + self.s.landmark_interval
        lm = min(near, key=lambda l: np.hypot(*(l.position - truth.position)))
        return {"landmark": lm.name,
                "position": truth.position + self.rng.normal(0, self.s.landmark_std, 2)}
