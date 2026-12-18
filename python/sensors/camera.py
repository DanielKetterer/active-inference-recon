"""Search camera: one look every camera_look_interval s while sweeping. The
true footprint is a disk of diameter camera_swath under the aircraft. The
report is detect/miss for that footprint: P(detect) = Pd if a target is in
it, else Pfa. The report does not say where the footprint was."""

import numpy as np


class Camera:
    def __init__(self, cfg, target_positions, rng):
        self.s, self.rng = cfg.sensors, rng
        self.targets = np.asarray(target_positions, dtype=float).reshape(-1, 2)
        self.next_t = 0.0

    def target_in_footprint(self, truth):
        if len(self.targets) == 0:
            return False
        d = np.linalg.norm(self.targets - truth.position, axis=1)
        return bool(np.any(d <= self.s.camera_swath / 2))

    def read(self, truth, sweeping=True):
        if not sweeping or truth.t + 1e-9 < self.next_t:
            return None
        self.next_t = truth.t + self.s.camera_look_interval
        p = self.s.camera_pd if self.target_in_footprint(truth) else self.s.camera_pfa
        return {"detect": bool(self.rng.random() < p)}
