"""N8 ruling bg: tactical point mass with height (model sec. 3.5).

Commands use absolute altitude in metres. Carry the whole immutable state
across segment boundaries, including the altitude loop's memory. A rollout
that raises InfeasibleFlight must be discarded before scoring.
"""

from dataclasses import dataclass
import math

import numpy as np

from aircraft.guidance3dof import Guidance3DOF, State3, wrap
from config import G0, isa_density


class InfeasibleFlight(ValueError):
    """The requested trajectory leaves the flight envelope."""


@dataclass(frozen=True, kw_only=True)
class HeightState(State3):
    h: float
    gamma: float = 0.0       # flight-path angle, radians, positive up
    i_h: float = 0.0         # integrated height error, m s
    dn: float = 0.0          # load increment above the level turn, g

    def as_array(self):
        return np.r_[super().as_array(), self.h, self.gamma, self.i_h, self.dn]


class GuidanceWithHeight(Guidance3DOF):
    def minimum_speed(self, s):
        """Bank-dependent level-flight margin at the current density and mass."""
        rho = isa_density(self.cfg, s.h)
        return self.v_min(s.phi, self.mass(s)) * math.sqrt(self.rho / rho)

    def _check(self, s):
        li = self.cfg.limits
        if abs(s.phi) > li.bank_max or math.cos(s.phi) < 1.0 / li.load_factor_max:
            raise InfeasibleFlight("bank outside level-turn limits")
        if s.V < self.minimum_speed(s):
            raise InfeasibleFlight("airspeed below v_min")
        if s.V > self.cfg.airframe.v_max_tas:
            raise InfeasibleFlight("airspeed above v_max_tas")

    def step(self, s, phi_c, V_c, wind, dt, *, h_c):
        """Advance one 3-DOF tick. Wind is horizontal, as in Guidance3DOF."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        self._check(s)
        cfg = self.cfg
        li, sd, pr = cfg.limits, cfg.sixdof, cfg.propulsion
        cp = math.cos(s.phi)
        level = 1.0 / cp
        # Preserve N1's exact speed lag and fuel convention on a level mission.
        if (s.h == h_c == cfg.atmosphere.altitude and s.gamma == s.i_h == s.dn == 0.0):
            flat, info = super().step(s, phi_c, V_c, wind, dt)
            new = HeightState(**vars(flat), h=s.h)
            self._check(new)
            throttle = info["fuel_flow"] * pr.eta_prop / (pr.bsfc * self.p_avail)
            return new, dict(info, n=level, throttle=throttle, h_dot=0.0, gamma_dot=0.0)

        m = self.mass(s)
        rho = isa_density(cfg, s.h)
        qS = 0.5 * rho * s.V ** 2 * self.S
        power = self.p_avail * (rho / self.rho) ** pr.lapse_exponent
        phi_c, _ = self.clip_commands(s, phi_c, V_c)
        lo = self.v_min(max(abs(phi_c), abs(s.phi)), m) * math.sqrt(self.rho / rho)
        V_c = min(cfg.airframe.v_max_tas, max(lo, V_c))
        phi = s.phi + (phi_c - s.phi) * (1 - math.exp(-dt / li.tau_phi))
        cg, sg = math.cos(s.gamma), math.sin(s.gamma)
        h_dot = s.V * sg

        # N7 altitude PID. Approximate pitch by gamma in the projection.
        error = h_c - s.h
        i_h = max(-200.0, min(200.0, s.i_h + dt * error))
        hdd = sd.alt_wn ** 2 * error - 2 * sd.alt_zeta * sd.alt_wn * h_dot + sd.alt_ki * i_h
        limit = min(li.load_factor_max, qS * cfg.aero.C_L_max / (li.stall_margin ** 2 * m * G0))
        n_c = max(0.0, min(limit, (1 + hdd / G0) / (cp * cg)))
        n = max(0.0, min(limit, level + s.dn))
        # First-order approximation to the pitch loop plus the elevator servo.
        tau = 2 * sd.pitch_zeta / sd.pitch_wn + li.servo_tau
        dn = n - level + (n_c - n) * (1 - math.exp(-dt / tau))

        # Request level-turn trim plus the N1 speed correction. Pay actual
        # induced drag and gravity out of the available thrust, even at full power.
        def drag(load):
            return qS * (self.cdp + self.k_ind * (load * m * G0 / qS) ** 2)

        accel = (V_c - s.V) * (1 - math.exp(-dt / li.tau_V)) / dt
        throttle = max(0.0, min(1.0, (drag(level) + m * accel) * s.V / power))
        thrust = throttle * power / s.V
        ff = throttle * power / pr.eta_prop * pr.bsfc
        V_dot = (thrust - drag(n)) / m - G0 * sg
        gamma_dot = G0 * (n * cp - cg) / s.V
        psi_dot = G0 * n * math.sin(s.phi) / (s.V * cg)
        air = s.V * cg * np.array([math.cos(s.psi), math.sin(s.psi)])
        ground = air + wind
        new = HeightState(s.x + dt * ground[0], s.y + dt * ground[1],
                          s.V + dt * V_dot, wrap(s.psi + dt * psi_dot), phi,
                          s.fuel_burned + dt * ff, h=s.h + dt * h_dot,
                          gamma=s.gamma + dt * gamma_dot, i_h=i_h, dn=dn)
        self._check(new)
        return new, dict(air_velocity=air, ground_velocity=ground, fuel_flow=ff,
                         phi_c=phi_c, V_c=V_c, psi_dot=psi_dot, n=n,
                         throttle=throttle, h_dot=h_dot, gamma_dot=gamma_dot)
