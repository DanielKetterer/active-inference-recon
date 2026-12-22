"""N8: one interacting-multiple-model filter per intruder (model sec. 5.3).

State [x, y, z, vx, vy, vz] in the world frame. Four intent modes, each linear:

    straight      constant horizontal velocity
    left, right   coordinated turn at +/- omega_0 (counter-clockwise positive)
    vertical      constant horizontal velocity, vertical speed driven (climb or
                  descend: one mode for both signs)

Vertical speed is a first-order Gauss-Markov process in every mode, narrow in
the first three and wide in the last. A return (range, bearing, elevation) is
converted to a position and its linearized covariance, so given the mode
sequence everything is linear and Gaussian. The IMM's only approximation is
then its merging: it keeps four Gaussians where the exact posterior has 4^k.

The filter is given the observer's position and heading as the agent
estimates them. It never reads the true state (spec rule 5).
"""

import math

import numpy as np

from config import Config
from inference.free_energy import logsumexp

MODES = ("straight", "left", "right", "vertical")
STRAIGHT, LEFT, RIGHT, VERTICAL = range(4)
H = np.hstack([np.eye(3), np.zeros((3, 3))])


def transition_matrix(cfg, dt):
    """Pi[i, j] = P(mode j at the next return | mode i now): the one-step
    equivalent of the switching chain, dwell taken by its expected sojourn."""
    stay = math.exp(-dt / cfg.traffic.sojourn)
    return np.full((4, 4), (1.0 - stay) / 3.0) + np.eye(4) * (stay - (1.0 - stay) / 3.0)


def mode_dynamics(cfg, dt):
    """F (4, 6, 6) and Q (4, 6, 6) for one step of dt."""
    tr = cfg.traffic
    F, Q = np.zeros((4, 6, 6)), np.zeros((4, 6, 6))
    a = math.exp(-dt / tr.vz_tau)
    for j, w in enumerate((0.0, tr.turn_rate, -tr.turn_rate, 0.0)):
        F[j] = np.eye(6)
        s, c = math.sin(w * dt), math.cos(w * dt)
        S, C = (s / w, (1 - c) / w) if w else (dt, 0.0)
        F[j][np.ix_((0, 1), (3, 4))] = [[S, -C], [C, S]]
        F[j][np.ix_((3, 4), (3, 4))] = [[c, -s], [s, c]]
        F[j][2, 5], F[j][5, 5] = tr.vz_tau * (1 - a), a
        q = tr.accel_noise ** 2
        for p, v in ((0, 3), (1, 4)):
            Q[j][p, p], Q[j][v, v] = q * dt ** 3 / 3, q * dt
            Q[j][p, v] = Q[j][v, p] = q * dt ** 2 / 2
        # exact Ornstein-Uhlenbeck step for vertical speed and its integral
        T, var = tr.vz_tau, (tr.vz_climb_std if j == VERTICAL else tr.vz_level_std) ** 2
        Q[j][5, 5] = var * (1 - a * a)
        Q[j][2, 5] = Q[j][5, 2] = var * T * (1 - a) ** 2
        Q[j][2, 2] = var * T * (2 * dt - T * (3 - 4 * a + a * a))
    return F, Q


def to_position(cfg, ret, own_pos, own_psi, psi_std=0.0):
    """A return {"range" (slant), "bearing", "elevation"} as a world position
    and its covariance (linearized). psi_std: the agent's own heading
    uncertainty, added to the bearing's. Its position uncertainty is left out:
    it moves the aircraft and every track together, so separation keeps none."""
    s = cfg.sensors
    r, th, el = ret["range"], own_psi + ret["bearing"], ret["elevation"]
    ct, st, ce, se = math.cos(th), math.sin(th), math.cos(el), math.sin(el)
    z = np.asarray(own_pos, float) + r * np.array([ce * ct, ce * st, se])
    J = np.array([[ce * ct, -r * ce * st, -r * se * ct],
                  [ce * st, r * ce * ct, -r * se * st],
                  [se, 0.0, r * ce]])
    R = np.diag([s.traffic_range_std, math.hypot(s.traffic_bearing_std, psi_std),
                 s.traffic_elevation_std]) ** 2
    return z, J @ R @ J.T


def kalman_update(m, P, z, R):
    """Position update for a batch (..., 6), (..., 6, 6); also ln N(z; Hm, S)."""
    S = P[..., :3, :3] + R
    Si = np.linalg.inv(S)
    K = P[..., :, :3] @ Si
    nu = z - m[..., :3]
    ll = -0.5 * (np.einsum("...i,...ij,...j->...", nu, Si, nu)
                 + np.linalg.slogdet(2 * math.pi * S)[1])
    P1 = P - K @ P[..., :3, :]
    return m + np.einsum("...ij,...j->...i", K, nu), 0.5 * (P1 + np.swapaxes(P1, -1, -2)), ll


def initial(cfg, z, R):
    """Mean and covariance from the first return: velocity is still unknown."""
    tr = cfg.traffic
    P = np.zeros((6, 6))
    P[:3, :3] = R
    P[3:, 3:] = np.diag([tr.init_speed_std, tr.init_speed_std, tr.init_vz_std]) ** 2
    return np.r_[z, np.zeros(3)], P


class TrafficIMM:
    def __init__(self, z, R, t=0.0, cfg=None):
        self.cfg = cfg or Config()
        self.t = t
        m, P = initial(self.cfg, z, R)
        self.m, self.P = np.repeat(m[None], 4, 0), np.repeat(P[None], 4, 0)
        self.mu = np.full(4, 0.25)

    def predict(self, dt):
        """Mix the four filters by the transition matrix, then move each. A
        missed return needs nothing more: detection is alike in every mode."""
        c = transition_matrix(self.cfg, dt) * self.mu[:, None]
        cbar = c.sum(0)
        w = c / cbar                                             # P(was i | now j)
        m0 = w.T @ self.m
        d = self.m[:, None] - m0[None]                           # (i, j, 6)
        P0 = np.einsum("ij,iab->jab", w, self.P) + np.einsum("ij,ija,ijb->jab", w, d, d)
        F, Q = mode_dynamics(self.cfg, dt)
        self.m = np.einsum("jab,jb->ja", F, m0)
        self.P = F @ P0 @ np.swapaxes(F, 1, 2) + Q
        self.mu, self.t = cbar, self.t + dt

    def update(self, z, R):
        """One return at the current time. Returns the surprise -ln p(z) under
        the IMM's own merged prediction (ruling i)."""
        self.m, self.P, ll = kalman_update(self.m, self.P, z, R)
        a = np.log(self.mu) + ll
        ev = logsumexp(a)
        self.mu = np.exp(a - ev)
        return -float(ev)

    def moments(self):
        """The mixture's mean and covariance over all modes."""
        m = self.mu @ self.m
        d = self.m - m
        return m, np.einsum("j,jab->ab", self.mu, self.P) + (self.mu[:, None] * d).T @ d

    def distance2(self, z, R):
        """Squared Mahalanobis distance of a return from the merged prediction."""
        m, P = self.moments()
        nu = z - m[:3]
        return float(nu @ np.linalg.solve(P[:3, :3] + R, nu))


def associate(tracks, returns, gate):
    """Gated nearest neighbour, closest pair first; each track and return used
    at most once. returns: [(z, R)]. Gives ({track: return}, unused returns)."""
    pairs = sorted((d, i, k) for i, tr in enumerate(tracks) for k, (z, R) in enumerate(returns)
                   if (d := tr.distance2(z, R)) <= gate)
    out, used = {}, set()
    for _, i, k in pairs:
        if i not in out and k not in used:
            out[i] = k
            used.add(k)
    return out, [k for k in range(len(returns)) if k not in used]


class Tracks:
    """Every track the tactical level holds. The sensor has no false alarms, so
    one unclaimed return starts a track; a track without a return for
    traffic.drop_after seconds is dropped. Until then a lost intruder is
    carried forward on prediction, which is what turning away blind costs."""

    def __init__(self, cfg=None):
        self.cfg = cfg or Config()
        self.live = {}                    # id -> filter
        self.last = {}                    # id -> time of its last return
        self.next_id = 0

    def predict(self, t):
        for f in self.live.values():
            if t > f.t + 1e-9:
                f.predict(t - f.t)

    def observe(self, t, returns, own_pos, own_psi, psi_std=0.0):
        """One sensor sweep (a list, possibly empty). Returns {track id: surprise}
        for the tracks that were updated."""
        self.predict(t)
        zs = [to_position(self.cfg, r, own_pos, own_psi, psi_std) for r in returns]
        ids = list(self.live)
        got, new = associate([self.live[i] for i in ids], zs, self.cfg.traffic.gate)
        surprise = {}
        for i, k in got.items():
            surprise[ids[i]] = self.live[ids[i]].update(*zs[k])
            self.last[ids[i]] = t
        for k in new:
            self.live[self.next_id] = TrafficIMM(*zs[k], t=t, cfg=self.cfg)
            self.last[self.next_id] = t
            self.next_id += 1
        for i in [i for i in self.live if t - self.last[i] > self.cfg.traffic.drop_after]:
            del self.live[i], self.last[i]
        return surprise
