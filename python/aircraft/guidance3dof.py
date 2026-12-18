"""N1: 3-DOF guidance model and fuel model (mathematical_model.md sec. 3.1).

State [x, y, V, psi, phi, fuel_burned] at fixed altitude. V is true airspeed.
Commands are bank phi_c and airspeed V_c. Wind enters only through
xdot, ydot (the air-relative turn is a circle; the ground track a trochoid).

Decisions this physics changes: turns and speed cost fuel (mission plans,
orbit-or-not), headwinds cost time and therefore fuel (the budget binds),
turn radius sets how fast a plan can change heading (primitive geometry).
"""

from dataclasses import dataclass, replace
import math

import numpy as np

from config import Config, derived, isa_density, G0


@dataclass(frozen=True)
class State3:
    x: float
    y: float
    V: float
    psi: float
    phi: float
    fuel_burned: float = 0.0

    def as_array(self):
        return np.array([self.x, self.y, self.V, self.psi, self.phi, self.fuel_burned])


def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return math.pi - (math.pi - a) % (2 * math.pi)


class Guidance3DOF:
    def __init__(self, cfg=None):
        self.cfg = cfg or Config()
        d = derived(self.cfg)
        self.S = d["wing_area"][0]
        self.k_ind = d["k_induced"][0]
        self.cdp = d["C_D_p"][0]
        self.rho = isa_density(self.cfg, self.cfg.atmosphere.altitude)
        self.p_avail = d["power_available"][0]   # thrust power, W

    # ------------------------------------------------------------ physics
    def mass(self, s):
        return self.cfg.airframe.mass_mtow - s.fuel_burned

    def power_required(self, V, phi, mass):
        """Thrust power for level flight at bank phi: q S V (C_D_p + k C_L^2)."""
        q = 0.5 * self.rho * V * V
        cl = mass * G0 / (math.cos(phi) * q * self.S)
        return q * self.S * V * (self.cdp + self.k_ind * cl * cl)

    def fuel_flow(self, V, phi, mass):
        """kg/s: shaft power = thrust power / eta_prop, times bsfc."""
        pr = self.cfg.propulsion
        p = min(self.power_required(V, phi, mass), self.p_avail)
        return p / pr.eta_prop * pr.bsfc

    def v_stall(self, phi, mass):
        return math.sqrt(2 * mass * G0 / (math.cos(phi) * self.rho * self.S
                                          * self.cfg.aero.C_L_max))

    def v_min(self, phi, mass):
        return self.cfg.limits.stall_margin * self.v_stall(phi, mass)

    def clip_commands(self, s, phi_c, V_c):
        li = self.cfg.limits
        phi_lim = min(li.bank_max, math.acos(1.0 / li.load_factor_max))
        phi_c = max(-phi_lim, min(phi_lim, phi_c))
        m = self.mass(s)
        lo = self.v_min(max(abs(phi_c), abs(s.phi)), m)
        V_c = max(lo, min(self.cfg.airframe.v_max_tas, V_c))
        return phi_c, V_c

    def turn_radius(self, V, phi):
        """Air-relative steady turn radius V^2 / (g tan phi)."""
        return V * V / (G0 * math.tan(abs(phi)))

    # ------------------------------------------------------------ stepping
    def step(self, s, phi_c, V_c, wind, dt):
        """Advance one step. wind = (w_x, w_y) at the aircraft. Returns
        (new_state, info) with the air and ground velocities used."""
        li = self.cfg.limits
        phi_c, V_c = self.clip_commands(s, phi_c, V_c)
        m = self.mass(s)
        # position: ground velocity = air velocity + wind (the wind triangle)
        air = np.array([s.V * math.cos(s.psi), s.V * math.sin(s.psi)])
        ground = air + np.asarray(wind, dtype=float)
        # heading: exact for constant V and phi over the step
        psi_dot = G0 * math.tan(s.phi) / s.V
        # first-order lags, exact discretization
        a_phi = 1.0 - math.exp(-dt / li.tau_phi)
        a_V = 1.0 - math.exp(-dt / li.tau_V)
        phi_new = s.phi + (phi_c - s.phi) * a_phi
        dV = (V_c - s.V) * a_V
        # cannot accelerate beyond the power surplus
        surplus = self.p_avail - self.power_required(s.V, s.phi, m)
        dV_power = surplus / (m * s.V) * dt
        if surplus >= 0.0:
            if dV > 0.0:
                dV = min(dV, dV_power)
        else:
            dV = min(dV, dV_power)      # a deficit bleeds speed regardless
        ff = self.fuel_flow(s.V, s.phi, m)
        new = State3(x=s.x + ground[0] * dt, y=s.y + ground[1] * dt,
                     V=s.V + dV, psi=wrap(s.psi + psi_dot * dt), phi=phi_new,
                     fuel_burned=s.fuel_burned + ff * dt)
        return new, {"air_velocity": air, "ground_velocity": ground,
                     "fuel_flow": ff, "phi_c": phi_c, "V_c": V_c,
                     "psi_dot": psi_dot}


def heading_hold_bank(psi, psi_target, gain=1.5, bank_max=30 * math.pi / 180):
    """A simple test pilot: bank toward a target heading."""
    return max(-bank_max, min(bank_max, gain * wrap(psi_target - psi)))
