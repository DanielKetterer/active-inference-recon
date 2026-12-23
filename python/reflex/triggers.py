"""N9: the detected triggers (spec, Reflex): a measurement crosses a limit. They
hold no belief and look at nothing ahead, which is what the inferred trigger is
compared with."""

import math

from config import Config


class DetectedTraffic:
    """An intruder measured inside detect_range and closing. Closing: nearer than
    the return closest to it in the sweep before."""

    def __init__(self, cfg=None, limit=None):
        self.cfg = cfg or Config()
        self.limit = self.cfg.reflex.detect_range if limit is None else limit
        self.before = []

    @staticmethod
    def _gap(a, b):
        th = math.remainder(a["bearing"] - b["bearing"], 2 * math.pi)
        r = a["range"], b["range"]
        return math.sqrt(max(r[0] ** 2 + r[1] ** 2 - 2 * r[0] * r[1] * math.cos(th), 0.0))

    def sweep(self, returns):
        """One sensor sweep. True if any return trips the limit."""
        hit = False
        for a in returns:
            if a["range"] < self.limit and self.before:
                b = min(self.before, key=lambda b: self._gap(a, b))
                hit |= a["range"] < b["range"]
        if returns:                       # a missed sweep keeps the last one
            self.before = list(returns)
        return hit


class DetectedShear:
    """Measured airspeed, averaged over the last second, below the approach speed
    by more than detect_speed_loss."""

    def __init__(self, V, cfg=None, limit=None):
        self.cfg = cfg or Config()
        self.V = V
        self.limit = self.cfg.reflex.detect_speed_loss if limit is None else limit
        self.last = []

    def sample(self, V_meas):
        self.last = (self.last + [V_meas])[-round(self.cfg.sensors.air_rate):]
        return self.V - sum(self.last) / len(self.last) > self.limit
