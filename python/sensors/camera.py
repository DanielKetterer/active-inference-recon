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
        self.true_hits = set()      # truth log (N5): targets that produced a detection

    def _in_footprint(self, truth):
        if len(self.targets) == 0:
            return np.zeros(0, bool)
        d = np.linalg.norm(self.targets - truth.position, axis=1)
        return d <= self.s.camera_swath / 2

    def target_in_footprint(self, truth):
        return bool(np.any(self._in_footprint(truth)))

    def read(self, truth, sweeping=True):
        if not sweeping or truth.t + 1e-9 < self.next_t:
            return None
        self.next_t = truth.t + self.s.camera_look_interval
        inside = self._in_footprint(truth)
        p = self.s.camera_pd if inside.any() else self.s.camera_pfa
        det = bool(self.rng.random() < p)
        if det and inside.any():
            self.true_hits.update(int(i) for i in np.flatnonzero(inside))
        return {"detect": det}
