"""N1: wind = steady vector + Dryden turbulence (mathematical_model.md sec. 4.1).

Dryden, MIL-F-8785C form, medium/high altitude (L_u = L_v = L):
    H_u(s) = s_u sqrt(2L/(pi V)) / (1 + (L/V) s)
    H_v(s) = s_v sqrt(L/(pi V)) (1 + sqrt3 (L/V) s) / (1 + (L/V) s)^2
These are the one-sided PSDs in omega when driven by white noise whose
two-sided intensity is pi, so the output variance is s^2.

The filters are discretized exactly (Van Loan): x_{k+1} = Ad x_k + e_k with
e_k ~ N(0, Qd), y_k = C x_k. The sampled process then has exactly the
continuous process's autocorrelation at the sample times.

Only the horizontal components are built here. The vertical gust changes no
decision at the fixed-altitude levels; it arrives with the 6-DOF model (N7).
Body axes: u along the heading, v to the left (config frame convention).

Microburst cells (N9) are not built yet: a stated limitation of N1.
"""

import math

import numpy as np
from scipy.linalg import expm, cholesky
from scipy import signal

from config import Config, turbulence_sigma


def dryden_ss(sigma, L, V, axis):
    """Continuous state-space (A, B, C) with unit-intensity input scaled in B
    so that the input is white noise of two-sided intensity pi."""
    T = L / V
    q = math.sqrt(math.pi)
    if axis == "u":
        k = sigma * math.sqrt(2 * L / (math.pi * V))
        A = np.array([[-1.0 / T]])
        B = np.array([[q]])
        C = np.array([[k / T]])
    elif axis == "v":
        k = sigma * math.sqrt(L / (math.pi * V))
        # k (1 + sqrt3 T s) / (1 + T s)^2 = (k sqrt3/T s + k/T^2) / (s^2 + 2/T s + 1/T^2)
        A = np.array([[0.0, 1.0], [-1.0 / T ** 2, -2.0 / T]])
        B = np.array([[0.0], [q]])
        C = np.array([[k / T ** 2, k * math.sqrt(3) / T]])
    else:
        raise ValueError(axis)
    return A, B, C


def dryden_psd(sigma, L, V, axis, omega):
    """One-sided PSD in omega (rad/s): integral over [0, inf) is sigma^2."""
    T = L / V
    if axis == "u":
        return sigma ** 2 * 2 * L / (math.pi * V) / (1 + (T * omega) ** 2)
    return sigma ** 2 * L / (math.pi * V) * (1 + 3 * (T * omega) ** 2) / (1 + (T * omega) ** 2) ** 2


def discretize(A, B, dt):
    """Exact discretization of xdot = A x + B n (n white, unit intensity)."""
    n = A.shape[0]
    M = np.zeros((2 * n, 2 * n))
    M[:n, :n] = -A
    M[:n, n:] = B @ B.T
    M[n:, n:] = A.T
    E = expm(M * dt)
    Ad = E[n:, n:].T
    Qd = Ad @ E[:n, n:]
    Qd = 0.5 * (Qd + Qd.T)
    return Ad, Qd


class DrydenTurbulence:
    """Horizontal Dryden gusts sampled every dt at nominal airspeed V
    (frozen field: the aircraft's speed sets the time scale)."""

    def __init__(self, cfg=None, intensity="light", V=None, dt=0.1, rng=None):
        self.cfg = cfg or Config()
        self.V = V or self.cfg.airframe.v_cruise
        self.dt = dt
        self.sigma = turbulence_sigma(self.cfg, intensity)
        self.L = self.cfg.atmosphere.dryden_L
        self.rng = rng or np.random.default_rng()
        self.models = {}
        for ax in ("u", "v"):
            A, B, C = dryden_ss(self.sigma, self.L, self.V, ax)
            Ad, Qd = discretize(A, B, dt)
            Lq = cholesky(Qd + 1e-300 * np.eye(len(Qd)), lower=True)
            P_inf = self._stationary(Ad, Qd)
            self.models[ax] = (Ad, Lq, C, P_inf)
        self.state = {ax: cholesky(m[3], lower=True) @ self.rng.standard_normal(m[0].shape[0])
                      for ax, m in self.models.items()}

    @staticmethod
    def _stationary(Ad, Qd):
        from scipy.linalg import solve_discrete_lyapunov
        P = solve_discrete_lyapunov(Ad, Qd)
        return 0.5 * (P + P.T)

    def step(self):
        """Next body-axis gust (u, v), in m/s."""
        out = []
        for ax in ("u", "v"):
            Ad, Lq, C, _ = self.models[ax]
            x = self.state[ax]
            out.append(float((C @ x)[0]))
            self.state[ax] = Ad @ x + Lq @ self.rng.standard_normal(len(x))
        return np.array(out)

    def series(self, n):
        """n samples of (u, v), vectorized with lfilter; starts stationary."""
        cols = []
        for ax in ("u", "v"):
            Ad, Lq, C, P_inf = self.models[ax]
            k = Ad.shape[0]
            e = self.rng.standard_normal((n, k))
            y = np.zeros(n)
            for j in range(k):
                num, den = signal.ss2tf(Ad, Lq[:, j:j + 1], C, np.zeros((1, 1)))
                y += signal.lfilter(num[0], den, e[:, j])
            # add the decaying response of a stationary initial state
            x0 = cholesky(P_inf, lower=True) @ self.rng.standard_normal(k)
            x = x0.copy()
            m = min(n, int(50 * self.L / self.V / self.dt) + 1)
            for i in range(m):
                y[i] += float((C @ x)[0])
                x = Ad @ x
            cols.append(y)
        return np.column_stack(cols)


class Wind:
    """Truth wind at the aircraft: steady world-frame vector plus body-axis
    gusts rotated into the world frame by the true heading."""

    def __init__(self, steady, turbulence=None):
        self.steady = np.asarray(steady, dtype=float)
        self.turbulence = turbulence

    def at(self, psi):
        if self.turbulence is None:
            return self.steady.copy()
        u, v = self.turbulence.step()
        c, s = math.cos(psi), math.sin(psi)
        return self.steady + np.array([c * u - s * v, s * u + c * v])
