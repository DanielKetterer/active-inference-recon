"""N9: the conflict belief (model sec. 5.4).

P(conflict | maneuver) is the probability that an intruder enters the volume the
reflex protects (670 m x 137 m, ruling cp) within T_h seconds if the aircraft
flies that maneuver. It is counted over sampled futures: `reflex.samples` per
intent and track, each drawn from the tracker's Gaussian for that intent and then
moved by the tracker's own motion model, switching included.

The random draws are fixed for the life of a track. Every maneuver is judged
against the same futures (common random numbers), and a new return moves P only
through the belief, not through fresh sampling noise, which would make the
trigger chatter.
"""

import math

import numpy as np

from aircraft.maneuvers import REPERTOIRE
from config import Config
from estimation.traffic_imm import mode_dynamics, transition_matrix


def inside(cfg, rel, horizontal=None, vertical=None):
    """In the reflex's protected volume? rel (..., 3): intruder minus aircraft."""
    r = cfg.reflex
    a = r.sep_horizontal if horizontal is None else horizontal
    b = r.sep_vertical if vertical is None else vertical
    return (rel[..., 0] ** 2 + rel[..., 1] ** 2 < a * a) & (np.abs(rel[..., 2]) < b)


class Futures:
    """One track's sampled futures, from the time of the last refresh."""

    def __init__(self, cfg, steps, rng):
        n = cfg.reflex.samples
        self.cfg, self.steps = cfg, steps
        self.start = rng.standard_normal((4, n, 6))
        self.noise = rng.standard_normal((steps, 4 * n, 6))
        self.switch = rng.random((steps, 4 * n))
        dt = cfg.reflex.grid_dt
        F, Q = mode_dynamics(cfg, dt)
        self.F, self.L = F, np.linalg.cholesky(Q + 1e-12 * np.eye(6))
        self.Pi = np.cumsum(transition_matrix(cfg, dt), axis=1)
        self.pos = self.weight = None

    def draw(self, track):
        """Sample from an IMM track as it stands now."""
        n = self.start.shape[1]
        L = np.linalg.cholesky(track.P + 1e-9 * np.eye(6))
        x = (track.m[:, None] + np.einsum("jab,jnb->jna", L, self.start)).reshape(-1, 6)
        mode = np.repeat(np.arange(4), n)
        self.weight = np.repeat(track.mu / n, n)
        self.pos = np.empty((self.steps + 1, 4 * n, 3))
        self.pos[0] = x[:, :3]
        for k in range(self.steps):
            mode = np.minimum((self.switch[k][:, None] > self.Pi[mode]).sum(1), 3)
            x = np.einsum("nab,nb->na", self.F[mode], x) \
                + np.einsum("nab,nb->na", self.L[mode], self.noise[k])
            self.pos[k + 1] = x[:, :3]


class ConflictBelief:
    SLACK = 2.0                          # seconds a set of futures stays usable

    def __init__(self, cfg=None, seed=0):
        self.cfg, self.seed = cfg or Config(), seed
        r = self.cfg.reflex
        self.steps = round((r.T_h + self.SLACK) / r.grid_dt)
        self.t, self.futures = None, {}
        # where in its funnel the aircraft ends up: one draw per future
        self.own_z = np.random.default_rng([seed, 9100]).standard_normal((4 * r.samples, 3))

    def refresh(self, t, tracks):
        """New futures from estimation.traffic_imm.Tracks, already predicted to t."""
        self.t = t
        for i in [i for i in self.futures if i not in tracks.live]:
            del self.futures[i]
        for i, track in tracks.live.items():
            if i not in self.futures:
                self.futures[i] = Futures(self.cfg, self.steps,
                                          np.random.default_rng([self.seed, 9101, i]))
            self.futures[i].draw(track)

    def grid(self, t):
        """Indices of the futures' time steps in [t, t + T_h], and those times from t."""
        dt = self.cfg.reflex.grid_dt
        k = np.arange(self.steps + 1)
        tau = self.t + k * dt - t
        keep = (tau >= -1e-9) & (tau <= self.cfg.reflex.T_h + 1e-9)
        return k[keep], np.maximum(tau[keep], 0.0)

    def probability(self, t, own):
        """P(conflict within T_h) for each maneuver. own(tau, z) gives the aircraft's
        positions (maneuvers, len(tau), len(z), 3) at tau seconds from now."""
        if not self.futures:
            return np.zeros(len(own(np.zeros(1), self.own_z[:1])))
        k, tau = self.grid(t)
        p = own(tau, self.own_z)
        clear = np.ones(len(p))
        for f in self.futures.values():
            hit = inside(self.cfg, f.pos[k][None] - p).any(axis=1)
            clear *= 1.0 - hit @ f.weight
        return 1.0 - clear


class OwnPaths:
    """Where each maneuver takes the aircraft, looked up in its funnel (N7). No
    planning: the funnel's mean and covariance, moved to where the aircraft is now
    and turned to its track. Continue holds the present turn and climb rates, the
    climb until the height the level above has asked for."""

    def __init__(self, t, mean, root, names=REPERTOIRE):
        """t (K,), mean (A, K, 3) and covariance roots (A, K, 3, 3) of the maneuvers
        `names`, for the state the aircraft is in (reflex.funnels.FunnelGrid.at)."""
        self.names, self.t, self.mean, self.L = tuple(names), t, mean, root
        self.drawn, self.z = {}, None

    @classmethod
    def of(cls, funnels):
        """From {name: aircraft.maneuvers.Funnel}."""
        f = list(funnels.values())
        return cls(f[0].t, np.array([a.mean for a in f]), np.linalg.cholesky(np.array([a.cov for a in f])), funnels)

    def _path(self, a, z):
        """Maneuver a's path for each draw z, at the funnel's own times: (K, n, 3),
        worked out once for as long as the same draws are used."""
        if self.z is not z:
            self.drawn, self.z = {}, z
        if a not in self.drawn:
            self.drawn[a] = self.mean[a][:, None] + z @ np.swapaxes(self.L[a], 1, 2)
        return self.drawn[a]

    def _at(self, table, tau):
        dt = self.t[1] - self.t[0]
        i = np.clip((tau / dt).astype(int), 0, len(self.t) - 2)
        w = np.clip(tau / dt - i, 0.0, 1.0)[:, None, None]
        return (1 - w) * table[i] + w * table[i + 1]

    def __call__(self, pos, psi, turn=0.0, climb=0.0, names=None, level=None):
        """own(tau, z) for ConflictBelief.probability. World frame: psi and turn
        are counter-clockwise, so a funnel's cross track (right) enters negated.
        level: the commanded height, where a climb or descent on Continue stops."""
        pick = [self.names.index(n) for n in names or self.names]

        def own(tau, z):
            m = np.stack([self._at(self._path(a, z), tau) for a in pick])
            along, left, up = m[..., 0], -m[..., 1], m[..., 2]
            if "continue" in (names or self.names) and (turn or climb):
                a = (names or self.names).index("continue")
                ang = 0.5 * turn * tau[:, None]           # chord of a steady turn
                chord = np.sinc(ang / math.pi)
                x, y = along[a].copy(), left[a].copy()
                along[a] = chord * x * np.cos(ang) - y * np.sin(ang)
                left[a] = chord * x * np.sin(ang) + y * np.cos(ang)
                rise = climb * tau
                if level is not None:                # already past it, or moving away: no stop
                    left_to_go = level - pos[2]
                    if left_to_go * climb > 0:
                        rise = np.clip(rise, -abs(left_to_go), abs(left_to_go))
                up[a] = up[a] + rise[:, None]
            c, s = math.cos(psi), math.sin(psi)
            return np.stack([pos[0] + c * along - s * left, pos[1] + s * along + c * left,
                             pos[2] + up], axis=-1)
        return own
