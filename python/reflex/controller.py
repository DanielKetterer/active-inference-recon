"""N9: the reflex controller (model sec. 8). One look-up per tick, no planning.

    precision   pi = pi_0 + kappa max(0, ln P(hazard) - ln theta)
    engage      pi > pi_tactical, and some maneuver beats Continue
    maneuver    argmin of G(a) = price x P(hazard | a) - ln E(a)
                E: habit_continue nats in favour of Continue
    release     P(hazard) below release_ratio of the engaging level, and nothing
                detected in the latest measurement (it would count as P = 1)

P(hazard) is for handing back, or staying handed back: the smaller of P if the
aircraft holds its present turn and climb and P if it levels off. A turn the
tactical level can simply stop is not an emergency. While a maneuver is flown
only levelling off counts, since the maneuver itself will end. Judging the two
sides by different measures made the switch flip at every tick (N9, batch 2).

With constant precisions this is a threshold on P (ruling h). A detected hazard
is taken as certain, P = 1. Three agents share all of it but the triggers:

    full      inferred or detected
    detect    detected only (spec: detection-only)
    none      never engages (spec: no reflex)

A fourth, `react`, is detection-only without the belief's veto: it engages on every
detection, whether or not a maneuver is expected to help. The ROC needs it (ruling
db): given a long enough range, detection-only is always detecting, and what then
decides is the belief it was meant to do without.

Against traffic it also waits until the traffic has passed. A maneuver is kept for
as long as its funnel reaches, T_h. If the hazard is still there then, the reflex
looks up its next maneuver from the state it is in, levelling off among them,
within the same activation.
"""

import math
import os

import numpy as np
from scipy.special import ndtr

from config import Config, G0, derived, hazard_price, isa_density, turbulence_sigma
from reflex.conflict import ConflictBelief, OwnPaths
from reflex.funnels import FunnelGrid
from reflex.shear import ShearBelief
from reflex.triggers import DetectedShear, DetectedTraffic

AGENTS = ("full", "detect", "none")
REACT = "react"
CLIMBS = ("pull_up", "shear_escape")


def slowest_climb(cfg, mass, h):
    """Airspeed at which a climb has to end: the stall margin and climb_reserve."""
    stall = math.sqrt(2 * mass * G0 / (isa_density(cfg, h) * derived(cfg)["wing_area"][0] * cfg.aero.C_L_max))
    return cfg.limits.stall_margin * stall + cfg.reflex.climb_reserve


def precision(cfg, p, theta):
    r = cfg.reflex
    return r.pi_0 + r.kappa * max(0.0, math.log(max(p, 1e-12)) - math.log(theta))


def engage_level(cfg, theta):
    """The P(hazard) at which the reflex's precision passes the tactical level's."""
    r = cfg.reflex
    return theta * math.exp((r.pi_tactical - r.pi_0) / r.kappa)


class Switch:
    """Who flies: the arbitration with hysteresis, for either hazard. Holds no
    model of the hazard, only the rule."""

    def __init__(self, agent, cfg=None, theta=None):
        if agent not in (*AGENTS, REACT):
            raise ValueError(f"unknown reflex agent {agent!r}")
        self.agent, self.cfg = agent, cfg or Config()
        self.theta = self.cfg.reflex.theta_default if theta is None else theta
        self.flying, self.since, self.cause, self.pi = None, None, None, 0.0
        self.events = []                       # activations: start, end, cause, maneuver

    def wants(self, t, p, detected):
        """Precision now, and which trigger lifted it above the tactical level's.
        Within T_h of handing back, a detection alone is not news: P has to pass the
        engaging level again. Without this the two thresholds of a detected hazard
        would lie side by side."""
        r = self.cfg.reflex
        if detected and self.events and t - self.events[-1]["end"] < r.T_h:
            detected = p > engage_level(self.cfg, self.theta) and self.agent != REACT
        seen = precision(self.cfg, 1.0, self.theta) if detected else r.pi_0
        inferred = precision(self.cfg, p, self.theta) if self.agent == "full" else r.pi_0
        self.pi = r.pi_0 if self.agent == "none" else max(seen, inferred)
        if self.pi <= r.pi_tactical or self.agent == "none":
            return None
        return "inferred" if inferred > r.pi_tactical else "detected"

    def engage(self, t, maneuver, cause):
        self.flying, self.since, self.cause = maneuver, t, cause
        self.events.append(dict(start=t, end=None, cause=cause, maneuver=maneuver, then=[]))

    def change(self, t, maneuver):
        self.flying, self.since = maneuver, t
        self.events[-1]["then"].append(maneuver)

    def may_release(self, p_after, detected):
        return not detected and p_after < self.cfg.reflex.release_ratio * min(engage_level(self.cfg, self.theta), 1.0)

    def release(self, t):
        self.events[-1]["end"] = t
        self.flying = self.since = self.cause = None


class ConflictReflex:
    """The reflex against other traffic."""

    def __init__(self, agent="full", cfg=None, seed=0, theta=None, detect_range=None, grid=None):
        self.cfg = cfg or Config()
        self.switch = Switch(agent, self.cfg, theta)
        self.belief = ConflictBelief(self.cfg, seed)
        self.detector = DetectedTraffic(self.cfg, detect_range)
        self.grid = grid or FunnelGrid(self.cfg)
        self.price = hazard_price(self.cfg, "loss_of_separation")
        self.detected, self.p, self.G, self.state = False, 0.0, None, None

    def observe(self, t, returns, tracks):
        """One sensor sweep, after the tracker has taken it in."""
        self.detected = self.detector.sweep(returns)
        self.belief.refresh(t, tracks)
        self.tracks = tracks

    def look_up(self, own):
        """The funnels for the state the aircraft is in, renewed when it has changed."""
        now = np.array([own["V"], own["bank"], own["climb"]])
        if self.state is None or (np.abs(now - self.state) > (1.0, 0.03, 1.0)).any():
            m, V, t = own["mass"], own["V"], self.grid.t
            self.here = OwnPaths(t, *self.grid.at(m, V, own["bank"], own["climb"]))
            self.level = OwnPaths(t, *self.grid.at(m, V))
            self.state = now
            self.slowest = slowest_climb(self.cfg, m, own["pos"][2])

    def offered(self, own):
        """Every maneuver, less the climbs once there is no airspeed to spend on one."""
        return tuple(n for n in self.here.names if n not in CLIMBS or own["V"] > self.slowest)

    def approaching(self, own):
        """Is a track, at its mean, still to pass within T_h and within the tactical
        level's distance?"""
        v = own["V"] * np.array([math.cos(own["psi"]), math.sin(own["psi"])])
        for f in self.tracks.live.values():
            m = f.moments()[0]
            d, w = m[:2] - own["pos"][:2], m[3:5] - v
            t = -float(d @ w) / max(float(w @ w), 1.0)
            if 0.0 < t < self.cfg.reflex.T_h and np.hypot(*(d + t * w)) < self.cfg.tactical.sep_horizontal:
                return True
        return False

    def risks(self, t, own, names):
        """P(conflict) for maneuvers begun here and now; "continue" levels off."""
        return self.belief.probability(t, self.here(own["pos"], own["psi"], names=names))

    def risk_of_holding(self, t, own):
        """P(conflict) if the present turn and climb go on."""
        return float(self.belief.probability(t, self.level(
            own["pos"], own["psi"], own["turn"], own["climb"], ("continue",), own["level"]))[0])

    def act(self, t, own):
        """own: pos, psi (ground track), V, mass, bank (positive right), turn and climb
        rate, level (the height commanded). Returns the maneuver to fly, or None."""
        sw = self.switch
        if sw.agent == "none" or not self.belief.futures:
            if sw.flying:
                sw.release(t)
            self.p = 0.0
            sw.wants(t, 0.0, False)
            return None
        self.look_up(own)
        if sw.flying:
            self.p = float(self.risks(t, own, ("continue",))[0])       # level off and hand back
            sw.pi = max(precision(self.cfg, self.p, sw.theta), self.cfg.reflex.pi_tactical)
            if sw.may_release(self.p, self.detected or self.approaching(own)):
                sw.release(t)
            else:
                spent = own["V"] < self.slowest and sw.flying in CLIMBS
                if spent or t - sw.since >= self.cfg.reflex.T_h - 1e-9:
                    names = self.offered(own)
                    sw.change(t, names[int(np.argmin(np.round(self.risks(t, own, names), 9)))])
            return sw.flying
        self.p = float(self.risks(t, own, ("continue",))[0])
        if self.p > self.cfg.reflex.idle_p:
            self.p = min(self.p, self.risk_of_holding(t, own))
        cause = sw.wants(t, self.p, self.detected)
        if cause:
            names = self.offered(own)
            habit = self.cfg.reflex.habit_continue * np.array([n == "continue" for n in names])
            P = self.risks(t, own, names)
            P[names.index("continue")] = self.p if sw.agent != REACT else np.inf
            self.G = self.price * P - habit
            best = names[int(np.argmin(np.round(self.G, 9)))]
            if best != "continue":
                sw.engage(t, best, cause)
        return sw.flying


class ShearTable:
    """Lowest airspeed over stall speed if the aircraft goes on, or starts its
    escape, at a distance from a cell's core (experiments/n9_shear_table.py)."""

    PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "documentation",
                        "results", "n9_shear_table.npz")

    def __init__(self, belief, path=PATH):
        with np.load(path) as z:
            self.starts, cores, low = z["starts"], z["cores"], z["low"]
            strengths, radii = z["strengths"], z["radii"]
        i, j = np.searchsorted(strengths, belief.strength), np.searchsorted(radii, belief.radius)
        assert np.allclose(strengths[i], belief.strength) and np.allclose(radii[j], belief.radius)
        k = np.clip((belief.centre / (cores[1] - cores[0])).astype(int), 0, len(cores) - 2)
        w = np.clip((belief.centre - cores[k]) / (cores[1] - cores[0]), 0.0, 1.0)
        # (maneuver, start, cell of the belief)
        self.low = (1 - w) * low[:, :, i, j, k] + w * low[:, :, i, j, k + 1]
        self.centre = belief.centre

    def lowest(self, s):
        """(maneuver, cell) at distance s along the approach. Farther out than the
        table, its first row; past it, no harm left to do."""
        d = s - self.centre
        x = (d - self.starts[0]) / (self.starts[1] - self.starts[0])
        i = np.clip(x.astype(int), 0, len(self.starts) - 2)
        w, c = np.clip(x - i, 0.0, 1.0), np.arange(len(d))
        out = (1 - w) * self.low[:, i, c] + w * self.low[:, i + 1, c]
        return np.where(d > self.starts[-1], np.inf, out)


class ShearReflex:
    """The reflex on the approach, against wind shear. The aircraft's choice is to
    go on or to fly the wind-shear escape."""

    NAMES = ("continue", "shear_escape")

    def __init__(self, agent="full", cfg=None, V=50.0, theta=None, speed_loss=None, prior=None, table=None):
        self.cfg = cfg or Config()
        self.switch = Switch(agent, self.cfg, theta)
        self.belief = ShearBelief(self.cfg, V, prior=prior)
        self.detector = DetectedShear(V, self.cfg, speed_loss)
        self.table = table or ShearTable(self.belief)
        self.price = hazard_price(self.cfg, "loss_of_separation")      # one price: the aircraft
        # gusts the still-air table leaves out, over stall speed
        self.spread = turbulence_sigma(self.cfg, self.cfg.scenario.turbulence, h=0.0) \
            * self.cfg.approach.speed_ratio / V
        self.V, self.detected, self.p, self.G = V, False, 0.0, None

    def observe(self, s, z, tailwind, updraft, V_meas):
        """One air-data sample: the two residuals, and the measured airspeed."""
        self.belief.update(s, z, tailwind, updraft)
        self.detected = self.detector.sample(V_meas)

    def risks(self, s):
        """P(stall margin lost) if it goes on, and if it escapes from here."""
        z = (self.cfg.limits.stall_margin - self.table.lowest(s)) / self.spread
        return ndtr(z) @ self.belief.q[1:]

    def act(self, t, s):
        sw = self.switch
        self.p = self.belief.p_hazard(s)
        if sw.flying:
            sw.pi = max(precision(self.cfg, self.p, sw.theta), self.cfg.reflex.pi_tactical)
            if sw.may_release(self.p, self.detected):
                sw.release(t)
            return sw.flying
        cause = sw.wants(t, self.p, self.detected)
        if cause:
            self.G = self.price * self.risks(s) - self.cfg.reflex.habit_continue * np.array([1.0, 0.0])
            if self.G[1] < self.G[0]:
                sw.engage(t, "shear_escape", cause)
        return sw.flying
