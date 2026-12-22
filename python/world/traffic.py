"""N8: the simulated traffic (model sec. 5.3; proposed rulings bx and by).

Truth only: nothing here is given to the agent, which sees sensor returns.

`Intruder` flies one of four intents and switches among them: a minimum dwell,
then an exponential remainder. It moves over the ground; wind on traffic is
left out, since it changes no choice the tactical level makes.

`encounter(seed)` draws one member of the encounter set by rejection, in the
frame of an aircraft holding course. An encounter is kept when the outcome
hangs on the intent (ruling bk) and it has the label its seed calls for
(ruling bs): even seeds "forced", odd seeds "free".

`TrafficField` gives a mission encounters at a rate set by region (ruling bi).
"""

from dataclasses import dataclass
import math

import numpy as np

from config import Config, G0

STRAIGHT, LEFT, RIGHT, VERTICAL = range(4)
# futures an intruder may hold: intent, turn sign, climb sign, probability
FUTURES = ((STRAIGHT, 0, 0, 0.25), (LEFT, 1, 0, 0.25), (RIGHT, -1, 0, 0.25),
           (VERTICAL, 0, 1, 0.125), (VERTICAL, 0, -1, 0.125))


class Intruder:
    def __init__(self, pos, psi, speed, h0, rng, cfg=None, intent=None, climb=None):
        self.cfg, self.rng, self.h0 = cfg or Config(), rng, h0
        self.pos, self.psi, self.speed, self.vz = np.array(pos, float), psi, speed, 0.0
        self.age = 0.0
        self.log = []                                       # (age, intent) at each switch
        self._enter(int(rng.integers(4)) if intent is None else intent, climb)

    def _enter(self, intent, climb=None):
        self.intent = intent
        self.climb = (self.rng.choice((-1, 1)) if climb is None else climb) \
            if intent == VERTICAL else 0
        lo = self.cfg.tactical.intent_dwell_min
        self.left = lo + self.rng.exponential(self.cfg.encounters.dwell_mean - lo)
        self.log.append((self.age, intent))

    @property
    def velocity(self):
        return np.array([self.speed * math.cos(self.psi), self.speed * math.sin(self.psi), self.vz])

    def step(self, dt):
        e = self.cfg.encounters
        if self.left <= 1e-9:
            self._enter(int(self.rng.choice([m for m in range(4) if m != self.intent])))
        off = self.pos[2] - self.h0
        if abs(off) > e.altitude_band and self.climb * off > 0:
            self.climb = -self.climb
        w = {LEFT: 1, RIGHT: -1}.get(self.intent, 0) * self.cfg.traffic.turn_rate
        mid = self.psi + 0.5 * w * dt
        a = 1.0 - math.exp(-dt / e.climb_tau)
        vz = self.vz + (self.climb * e.climb_rate - self.vz) * a
        self.pos += dt * np.array([self.speed * math.cos(mid), self.speed * math.sin(mid),
                                   0.5 * (self.vz + vz)])
        self.psi, self.vz = self.psi + w * dt, vz
        self.left, self.age = self.left - dt, self.age + dt


def separation_lost(cfg, rel):
    """Inside both minima at once. rel (..., 3): intruder minus aircraft."""
    t = cfg.tactical
    rel = np.asarray(rel)
    return (np.hypot(rel[..., 0], rel[..., 1]) < t.sep_horizontal) \
        & (np.abs(rel[..., 2]) < t.sep_vertical)


# ------------------------------------------------------------ the encounter set
@dataclass(frozen=True)
class Encounter:
    """The start of one encounter, relative to an aircraft at the origin flying
    along +x at cruise: intruder position, heading and speed."""
    seed: int
    forced: bool
    pos: tuple
    psi: float
    speed: float
    intent: int
    climb: int
    loss_share: float            # P(loss) over held intents if the aircraft holds course
    stream: tuple = ()           # what seeds the intruder's own switching

    def intruder(self, cfg=None, own=(0.0, 0.0), own_psi=0.0, h0=None):
        """The live intruder, placed relative to an aircraft at `own`, heading own_psi."""
        cfg = cfg or Config()
        h0 = cfg.atmosphere.altitude if h0 is None else h0
        c, s = math.cos(own_psi), math.sin(own_psi)
        x, y, z = self.pos
        return Intruder((own[0] + c * x - s * y, own[1] + s * x + c * y, h0 + z),
                        self.psi + own_psi, self.speed, h0,
                        np.random.default_rng([*self.stream, 1]), cfg, self.intent, self.climb)


def _futures(cfg, pos, psi, speed, t):
    """Positions of n intruders holding each future: (n, 5, len(t), 3)."""
    e, w0 = cfg.encounters, cfg.traffic.turn_rate
    out = np.empty((len(pos), len(FUTURES), len(t), 3))
    for k, (_, turn, climb, _) in enumerate(FUTURES):
        w = turn * w0
        if turn:
            dx = (np.sin(psi[:, None] + w * t) - np.sin(psi[:, None])) / w
            dy = -(np.cos(psi[:, None] + w * t) - np.cos(psi[:, None])) / w
        else:
            dx, dy = np.cos(psi[:, None]) * t, np.sin(psi[:, None]) * t
        out[:, k, :, 0] = pos[:, None, 0] + speed[:, None] * dx
        out[:, k, :, 1] = pos[:, None, 1] + speed[:, None] * dy
        out[:, k, :, 2] = pos[:, None, 2] + climb * e.climb_rate * (
            t - e.climb_tau * (1 - np.exp(-t / e.climb_tau)))
    return out


def loses_sight_turning_away(cfg, pos, psi, speed):
    """The "forced" test (bs, bx). The aircraft turns away from the intruder's
    side at standard bank for one plan horizon while the intruder flies
    straight. True where the intruder leaves the field of regard on the way."""
    V, tc = cfg.airframe.v_cruise, cfg.tactical
    t = np.arange(0.0, tc.segment * tc.horizon + 0.5, 1.0)
    w = -np.where(pos[:, 1] >= 0, 1.0, -1.0)[:, None] \
        * G0 * math.tan(cfg.limits.bank_standard) / V
    ox, oy = V * np.sin(w * t) / w, V * (1 - np.cos(w * t)) / w
    dx = pos[:, None, 0] + speed[:, None] * np.cos(psi)[:, None] * t - ox
    dy = pos[:, None, 1] + speed[:, None] * np.sin(psi)[:, None] * t - oy
    off = np.arctan2(dy, dx) - w * t
    off = np.abs((off + np.pi) % (2 * np.pi) - np.pi)
    return (off > cfg.sensors.traffic_half_fov).any(1)


def draw(cfg, rng, n, ordinary=False):
    """n candidate starts and which of them qualify. Columns as in Encounter.
    ordinary: do not ask that the outcome hang on the intent."""
    e, s, V = cfg.encounters, cfg.sensors, cfg.airframe.v_cruise
    psi, speed = rng.uniform(-math.pi, math.pi, n), rng.uniform(*e.speed, n)
    tc = rng.uniform(*e.closest_time, n)
    miss, dz = rng.uniform(-e.miss_max, e.miss_max, n), rng.uniform(-e.height_max, e.height_max, n)
    rvx, rvy = speed * np.cos(psi) - V, speed * np.sin(psi)
    rv = np.maximum(np.hypot(rvx, rvy), 1e-6)
    pos = np.stack([-miss * rvy / rv - rvx * tc, miss * rvx / rv - rvy * tc, dz], 1)
    t = np.arange(0.0, e.window + 0.25, 0.5)
    fut = _futures(cfg, pos, psi, speed, t)
    fut[..., 0] -= V * t
    lost = separation_lost(cfg, fut)
    share = lost.any(2) @ np.array([f[3] for f in FUTURES])
    seen = (np.linalg.norm(pos, axis=1) <= s.traffic_max_range) \
        & (np.abs(np.arctan2(pos[:, 1], pos[:, 0])) <= s.traffic_half_fov)
    ok = seen & ~lost[:, :, t < e.first_loss_min].any((1, 2))
    if not ordinary:
        ok &= (share >= e.loss_share[0]) & (share <= e.loss_share[1])
    return pos, psi, speed, share, ok, loses_sight_turning_away(cfg, pos, psi, speed)


def encounter(seed, cfg=None, forced=None, ordinary=False):
    """Member `seed` of the encounter set. forced None: by the seed's parity.
    forced "any": whatever comes first (missions). ordinary: the diagnostic set
    (sec. 11 bz), any label and any loss share."""
    cfg = cfg or Config()
    key = [int(v) for v in np.atleast_1d(seed)]
    rng = np.random.default_rng([*key, 2 if ordinary else 0])
    want = "any" if ordinary else key[-1] % 2 == 0 if forced is None else forced
    for _ in range(200):
        pos, psi, speed, share, ok, lab = draw(cfg, rng, 256, ordinary)
        if want != "any":
            ok = ok & (lab == want)
        if ok.any():
            i = int(np.argmax(ok))
            k = int(rng.choice(len(FUTURES), p=[f[3] for f in FUTURES]))
            return Encounter(key[-1], bool(lab[i]), tuple(float(v) for v in pos[i]),
                             float(psi[i]), float(speed[i]), FUTURES[k][0], FUTURES[k][2],
                             float(share[i]), tuple(key))
    raise RuntimeError(f"no encounter for seed {seed}")


def encounter_group(seed, cfg=None):
    """The scored set (ruling ck): member `seed` of `encounter`, whose label it
    keeps, and one or two companions drawn by the same rules, any label."""
    cfg = cfg or Config()
    lo, hi = cfg.encounters.companions
    n = int(np.random.default_rng([seed, 3]).integers(lo, hi + 1))
    return [encounter(seed, cfg)] + [encounter([seed, 4, k], cfg, forced="any") for k in range(n)]


# ------------------------------------------------------------ traffic in missions
class TrafficField:
    """Encounters along a mission, at a rate set by the region flown over.

    The area is regions x regions squares; `busy_regions` of them, drawn by
    seed, are busy. Arrivals use one random number per tick whatever happens,
    and arrival k is the same encounter in every arm, so two arms of a paired
    run are identical until the aircraft flies differently."""

    def __init__(self, seed, area, cfg=None):
        self.cfg = cfg or Config()
        e = self.cfg.encounters
        self.seed, self.area = seed, area
        rng = np.random.default_rng([seed, 7001])
        self.busy = np.zeros(e.regions ** 2, bool)
        self.busy[rng.choice(e.regions ** 2, e.busy_regions, replace=False)] = True
        self.rng = np.random.default_rng([seed, 7002])
        self.live, self.count, self.arrivals = {}, 0, []

    def region(self, x, y):
        """Index of the region containing (x, y), clamped to the area."""
        n = self.cfg.encounters.regions
        c, r = (min(max(int(v / self.area * n), 0), n - 1) for v in (x, y))
        return r * n + c

    def rate(self, region):
        """True encounters per second in a region."""
        e = self.cfg.encounters
        return (e.rate_busy if self.busy[region] else e.rate_quiet) / 3600.0

    def step(self, dt, t, x, y, psi, h):
        e = self.cfg.encounters
        for i, a in list(self.live.items()):
            a.step(dt)
            if a.age > e.despawn_age or math.hypot(a.pos[0] - x, a.pos[1] - y) > e.despawn_range:
                del self.live[i]
        reg = self.region(x, y)
        if self.rng.random() < self.rate(reg) * dt and len(self.live) < self.cfg.scenario.intruders[1]:
            enc = encounter([self.seed, 7003, self.count], self.cfg, forced="any")
            self.live[self.count] = enc.intruder(self.cfg, (x, y), psi, h)
            self.arrivals.append((t, reg))
            self.count += 1

    def truth(self):
        """[(id, position, velocity)] for sensors.Truth.intruders."""
        return [(i, a.pos.copy(), a.velocity) for i, a in self.live.items()]
