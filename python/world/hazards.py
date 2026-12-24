"""N9: the hazard events the reflex level is scored on (proposed ruling cu).

Truth only: nothing here is given to an agent.

A conflict event is traffic that the sensor first picks up late, `onset` seconds
before it would enter the reflex volume if the aircraft held its course. Late
pick-up is what leaves work for a reflex: traffic seen half a minute out is moved
away from by the tactical level (0 of 32 such hazards got through it alone).
The intruder holds one intent, each equally likely, as in the tracker's prior.
It converges on purpose (spec): it aims at the inner half of the volume and closes
at 150 m/s or more. Slower or grazing traffic leaves every agent time enough.

Passing traffic (hazard False) is drawn the same way and never enters the volume
on a held course; reacting to it is a false activation. For it `entry` is the
time it is nearest, in units of the volume.
"""

from dataclasses import dataclass
import math

import numpy as np

from config import Config
from world.traffic import VERTICAL, Intruder

CENTRAL, CLOSING = 0.5, 150.0         # a hazard aims at the inner half of the volume, this fast (m/s)
LEAD_IN = 4.0                        # seconds flown before the traffic is picked up


@dataclass(frozen=True)
class ConflictEvent:
    """Relative to an aircraft at the origin, height h0, flying along +x at cruise."""
    seed: int
    onset: float
    hazard: bool
    pos: tuple
    psi: float
    speed: float
    vz: float
    intent: int
    climb: int
    nearest: float               # smallest distance on a held course, in volumes

    @property
    def entry(self):
        return LEAD_IN + self.onset

    @property
    def seen_from(self):
        return LEAD_IN

    def intruder(self, cfg, h0):
        x, y, z = self.pos
        a = Intruder((x, y, h0 + z), self.psi, self.speed, h0, np.random.default_rng(0), cfg,
                     self.intent, self.climb or None)
        a.left, a.vz = math.inf, self.vz
        return a


def volumes(cfg, rel):
    """Distance in units of the reflex volume: below 1 is inside. rel (..., 3)."""
    r = cfg.reflex
    return np.maximum(np.hypot(rel[..., 0], rel[..., 1]) / r.sep_horizontal,
                      np.abs(rel[..., 2]) / r.sep_vertical)


def conflict_event(seed, onset, hazard=True, cfg=None):
    """One event. The draw depends on the seed and on hazard, not on onset, so an
    onset sweep shows the same traffic picked up earlier or later (where it is in
    view that early; if not, the next draw)."""
    cfg = cfg or Config()
    e, V, dt = cfg.encounters, cfg.airframe.v_cruise, 0.1
    rng = np.random.default_rng([seed, 9300, int(hazard)])
    before, after = 30.0, 20.0
    n0, n1 = round(before / dt), round(after / dt)
    t = np.arange(-n0, n1 + 1) * dt
    r = cfg.reflex
    while True:
        # the state at the moment the traffic is nearest, then flown back and forth
        psi0, speed, intent = rng.uniform(-math.pi, math.pi), rng.uniform(*e.speed), int(rng.integers(4))
        climb = int(rng.choice((-1, 1))) if intent == VERTICAL else 0
        w = {1: 1, 2: -1}.get(intent, 0) * cfg.traffic.turn_rate
        vz = climb * e.climb_rate
        spread = CENTRAL if hazard else 3.0
        if math.hypot(speed * math.cos(psi0) - V, speed * math.sin(psi0)) < CLOSING:
            continue
        at = rng.uniform(-spread, spread, 3) * (r.sep_horizontal, r.sep_horizontal, r.sep_vertical)
        psi = psi0 + w * t
        step = speed * dt * np.stack([np.cos(psi + 0.5 * w * dt), np.sin(psi + 0.5 * w * dt)], -1)
        xy = np.vstack([np.zeros(2), np.cumsum(step[:-1], 0)])
        track = np.column_stack([xy - xy[n0] + at[:2] - np.column_stack([V * t, 0 * t]), at[2] + vz * t])
        d = volumes(cfg, track)
        if hazard:
            inside = np.flatnonzero(d < 1)
            if len(inside) == 0:
                continue
            k = int(inside[0])                               # the entry
        else:
            k = int(d.argmin())
            if d[k] < 1.05 or d[k] > 3.0:                    # clear of the edge, still near
                continue
        k0 = k - round((onset + LEAD_IN) / dt)
        ks = k - round(onset / dt)
        if k0 < 0 or d[k0:ks + 1].min() < 1.2 or k + round(10.0 / dt) >= len(t):
            continue
        view = track[ks:k + 1]
        if (np.abs(np.arctan2(view[:, 1], view[:, 0])) > cfg.sensors.traffic_half_fov).any() \
                or np.linalg.norm(view, axis=1).max() > cfg.sensors.traffic_max_range:
            continue
        return ConflictEvent(seed, onset, hazard, tuple(float(v) for v in track[k0]), float(psi[k0]),
                             speed, vz, intent, climb, float(d.min()))


# ------------------------------------------------------------- wind shear
@dataclass(frozen=True)
class ShearEvent:
    """One approach. hazard: a cell strong enough to take the stall margin of an
    aircraft that goes on, mostly; otherwise no cell, or one too weak to reach the
    alert level. Strength and radius are drawn between the belief's grid values."""
    seed: int
    hazard: bool
    strength: float
    radius: float
    core: float


def shear_event(seed, hazard=True, cfg=None):
    rng = np.random.default_rng([seed, 9301, int(hazard)])
    radius, core = rng.uniform(700.0, 1400.0), rng.uniform(1500.0, 4500.0)
    strength = rng.uniform(17.0, 28.0) if hazard else (0.0 if rng.random() < 0.5 else rng.uniform(3.0, 7.0))
    return ShearEvent(seed, hazard, float(strength), float(radius), float(core))
