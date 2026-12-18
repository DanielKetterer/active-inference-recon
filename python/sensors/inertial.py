"""Inertial: attitude (roll, pitch), body rates and specific force, with small
white noise and a slow Gauss-Markov drift on the rates. Used by the reflex
level and the 6-DOF autopilot (N7, N9); at the 3-DOF level the body rates of
a coordinated level turn are p = phidot, q = psidot sin(phi),
r = psidot cos(phi), and specific force is [Vdot, 0, n g] (n = 1/cos phi).
"""

import math

import numpy as np

from config import G0


class Inertial:
    def __init__(self, cfg, rng, dt):
        self.s, self.rng, self.dt = cfg.sensors, rng, dt
        self.a = math.exp(-dt / self.s.inertial_drift_tau)
        self.drift = rng.normal(0, self.s.inertial_drift_std, 3)

    def read(self, truth):
        s = self.s
        rates = np.array([truth.phi_dot, truth.psi_dot * math.sin(truth.phi),
                          truth.psi_dot * math.cos(truth.phi)])
        force = np.array([truth.V_dot, 0.0, G0 / math.cos(truth.phi)])
        out = {"attitude": np.array([truth.phi, 0.0]) + self.rng.normal(0, s.attitude_noise, 2),
               "rates": rates + self.drift + self.rng.normal(0, s.inertial_rate_noise, 3),
               "specific_force": force + self.rng.normal(0, s.inertial_accel_noise, 3)}
        self.drift = self.a * self.drift + self.rng.normal(
            0, s.inertial_drift_std * math.sqrt(1 - self.a ** 2), 3)
        return out
