"""Optical flow: ground velocity in the (true) body frame, per-axis noise of
flow_rel_std * V. Available every flow_interval s, not above flow_max_bank,
and dropped with probability flow_dropout (featureless terrain)."""

import math

import numpy as np


class OpticalFlow:
    def __init__(self, cfg, rng, dropout=None):
        self.s, self.rng = cfg.sensors, rng
        self.dropout = self.s.flow_dropout if dropout is None else dropout
        self.next_t = 0.0

    def read(self, truth):
        if truth.t + 1e-9 < self.next_t:
            return None
        self.next_t = truth.t + self.s.flow_interval
        if abs(truth.phi) > self.s.flow_max_bank or self.rng.random() < self.dropout:
            return None
        c, sn = math.cos(truth.psi), math.sin(truth.psi)
        vg = truth.ground_velocity
        body = np.array([c * vg[0] + sn * vg[1], -sn * vg[0] + c * vg[1]])
        return body + self.rng.normal(0, self.s.flow_rel_std * truth.V, 2)
