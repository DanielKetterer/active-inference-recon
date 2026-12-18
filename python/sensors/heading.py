"""Heading: hidden bias b. psi_meas = wrap(psi + b + noise)."""

import math


def wrap(a):
    return math.pi - (math.pi - a) % (2 * math.pi)


class Heading:
    def __init__(self, cfg, b, rng):
        self.s, self.b, self.rng = cfg.sensors, b, rng

    def read(self, truth):
        return wrap(truth.psi + self.b + self.rng.normal(0, self.s.heading_noise))
