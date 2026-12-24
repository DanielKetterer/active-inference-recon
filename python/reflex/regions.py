"""N9: the two links between the reflex and the levels above (model sec. 9).

    up      an activation report: where, why, and what it cost; and, for traffic
            that passed without one, that nothing happened
    down    the threshold theta for the region the aircraft is in

What the levels above hold per region is a Beta belief about the *share* of the
traffic met there that is a hazard. Not the traffic density: with a track already
in view, how many others there are says nothing about this one. The share does,
as the prior odds of a hazard (proposed ruling cy). The reflex's P is worked out
with even odds, so a region whose share is h multiplies those odds by

    r = [h / (1 - h)] / [h0 / (1 - h0)]          h0: the prior mean

and engaging when the corrected P passes the level L is engaging when P passes

    logit(level) = logit(L) - ln r

theta is that level taken back through the precision rule (sec. 8). The threshold
is low where traffic has meant trouble and high where it has not, as the spec asks,
and it is Bayes rather than a tuned curve.
"""

import math

import numpy as np

from config import Config
from reflex.controller import engage_level


def logit(p):
    return math.log(p / (1.0 - p))


class HazardShares:
    """The levels above: one Beta per region. link False: the cut arm. It goes on
    learning, and the reflex never hears of it."""

    def __init__(self, regions, cfg=None, link=True):
        self.cfg, self.link = cfg or Config(), link
        a, b = self.cfg.reflex.share_prior
        self.a, self.b = np.full(regions, float(a)), np.full(regions, float(b))
        self.costs = np.zeros(regions)                 # nats spent on activations, by region

    def share(self, region):
        return float(self.a[region] / (self.a[region] + self.b[region]))

    def report(self, region, report):
        """One meeting with traffic, as the reflex judged it (never the truth)."""
        self.a[region] += report["hazard"]
        self.b[region] += 1.0 - report["hazard"]
        self.costs[region] += report["cost"]

    def level(self, region):
        """The P(hazard) at which the reflex should take over in this region."""
        r = self.cfg.reflex
        base = engage_level(self.cfg, r.theta_default)
        if not self.link:
            return base
        a, b = r.share_prior
        x = logit(base) - logit(self.share(region)) + logit(a / (a + b))
        return min(max(1.0 / (1.0 + math.exp(-x)), r.level_range[0]), r.level_range[1])

    def theta(self, region):
        r = self.cfg.reflex
        return self.level(region) / math.exp((r.pi_tactical - r.pi_0) / r.kappa)


def activation_report(cfg, out):
    """What the reflex tells the levels above after one meeting (fly_conflict's
    result). hazard: its own highest P(conflict) while it had the traffic in view.
    cost: the deviation and fuel of the flight, priced as the tactical level prices
    them, if it took over; nothing if it did not."""
    ev = out["events"]
    return dict(hazard=float(min(out["peak_p"], 1.0)), activated=bool(ev), cause=ev[0]["cause"] if ev else None,
                maneuver=ev[0]["maneuver"] if ev else None, seconds=sum(e["end"] - e["start"] for e in ev),
                blind=out["blind"], cost=out["cost"] if ev else 0.0)
