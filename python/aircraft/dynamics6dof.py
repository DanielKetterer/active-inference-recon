"""N7: 6-DOF rigid-body model with actuators (mathematical_model.md sec. 3.4).

Beard-McLain rigid body with quaternion attitude, batched over runs: every
array has a leading batch axis n, so funnels (N9's Monte Carlo) and single
flights use the same code.

Frames: NED world, FRD body (config's world frame is x east, y north,
psi counter-clockwise from east; `to_world` converts at the boundary).

State x, shape (n, 18):
    0:3   p_n, p_e, p_d       position, m (p_d = -altitude)
    3:6   u, v, w             inertial velocity in body axes, m/s
    6:10  e0, e1, e2, e3      attitude quaternion (body to NED)
    10:13 p, q, r             body rates, rad/s
    13:17 da, de, dr, thr     actuator states: surfaces (rad), throttle (0..1)
    17    fuel_burned         kg

Rulings (sec. 11):
    an  drag is the 3-DOF parabolic polar on total C_L (no linear
        elevator-drag term); in stall it follows the linear lift, as in
        Beard-McLain, so drag rises through stall
    ao  the stall blend is centred so the peak C_L equals C_L_max
    ap  thrust = throttle * P_thrust / V_a, where P_thrust (derived
        power_available) already includes eta_prop; fuel flow =
        throttle * P_thrust / eta_prop * bsfc, the 3-DOF fuel model
    as  RK4 at sim.dt_6dof; the quaternion is renormalized after each step

Wind enters through the air-relative velocity: V_a,b = v_b - (R^T w_ned + gust_b).
Inertias are the scaled values in derived() and held fixed as fuel burns
(mass is not).

Decisions this physics changes (spec principle): whether an emergency
maneuver finishes inside T_h (roll-in, turn rate, power, stall margin,
saturation), which is why the reflex level needs it.
"""

from dataclasses import dataclass, field
import math

import numpy as np

from config import Config, derived, isa_density, G0, blended_lift

IDX = dict(pos=slice(0, 3), vel=slice(3, 6), quat=slice(6, 10), rate=slice(10, 13),
           act=slice(13, 17), fuel=17)
NX = 18


# ------------------------------------------------------------------ helpers
def quat_from_euler(phi, theta, psi):
    phi, theta, psi = (np.asarray(a, dtype=float) for a in (phi, theta, psi))
    cp, sp = np.cos(phi / 2), np.sin(phi / 2)
    ct, st = np.cos(theta / 2), np.sin(theta / 2)
    cs, ss = np.cos(psi / 2), np.sin(psi / 2)
    return np.stack([cs * ct * cp + ss * st * sp,
                     cs * ct * sp - ss * st * cp,
                     cs * st * cp + ss * ct * sp,
                     ss * ct * cp - cs * st * sp], axis=-1)


def euler(e):
    """(phi, theta, psi) from quaternions (n, 4); psi is NED yaw (from north,
    clockwise)."""
    e0, e1, e2, e3 = e[:, 0], e[:, 1], e[:, 2], e[:, 3]
    phi = np.arctan2(2 * (e0 * e1 + e2 * e3), e0 ** 2 + e3 ** 2 - e1 ** 2 - e2 ** 2)
    theta = np.arcsin(np.clip(2 * (e0 * e2 - e1 * e3), -1.0, 1.0))
    psi = np.arctan2(2 * (e0 * e3 + e1 * e2), e0 ** 2 + e1 ** 2 - e2 ** 2 - e3 ** 2)
    return phi, theta, psi


def rot_body_to_ned(e):
    """R (n, 3, 3) with v_ned = R v_body."""
    e0, e1, e2, e3 = e[:, 0], e[:, 1], e[:, 2], e[:, 3]
    R = np.empty((len(e), 3, 3))
    R[:, 0, 0] = e1 ** 2 + e0 ** 2 - e2 ** 2 - e3 ** 2
    R[:, 0, 1] = 2 * (e1 * e2 - e3 * e0)
    R[:, 0, 2] = 2 * (e1 * e3 + e2 * e0)
    R[:, 1, 0] = 2 * (e1 * e2 + e3 * e0)
    R[:, 1, 1] = e2 ** 2 + e0 ** 2 - e1 ** 2 - e3 ** 2
    R[:, 1, 2] = 2 * (e2 * e3 - e1 * e0)
    R[:, 2, 0] = 2 * (e1 * e3 - e2 * e0)
    R[:, 2, 1] = 2 * (e2 * e3 + e1 * e0)
    R[:, 2, 2] = e3 ** 2 + e0 ** 2 - e1 ** 2 - e2 ** 2
    return R


def to_world(x):
    """World-frame (config convention) position and heading:
    x_east, y_north, altitude, psi counter-clockwise from east."""
    _, _, psi_ned = euler(x[:, IDX["quat"]])
    psi = np.pi / 2 - psi_ned
    psi = np.pi - (np.pi - psi) % (2 * np.pi)
    return x[:, 1], x[:, 0], -x[:, 2], psi


def wind_world_to_ned(w):
    """(w_east, w_north) in the config's world frame -> NED (n, 3)."""
    w = np.atleast_2d(np.asarray(w, dtype=float))
    return np.stack([w[:, 1], w[:, 0], np.zeros(len(w))], axis=-1)


# ------------------------------------------------------------------ logging
@dataclass
class SaturationLog:
    """Per run, per actuator (da, de, dr, thr): seconds spent at the position
    limit and rate-limited, and the first time each happened (nan if never)."""
    n: int
    names: tuple = ("aileron", "elevator", "rudder", "throttle")
    pos_time: np.ndarray = None
    rate_time: np.ndarray = None
    first_pos: np.ndarray = None
    first_rate: np.ndarray = None

    def __post_init__(self):
        self.pos_time = np.zeros((self.n, 4))
        self.rate_time = np.zeros((self.n, 4))
        self.first_pos = np.full((self.n, 4), np.nan)
        self.first_rate = np.full((self.n, 4), np.nan)

    def record(self, t, dt, pos, rate):
        self.pos_time += pos * dt
        self.rate_time += rate * dt
        self.first_pos = np.where(np.isnan(self.first_pos) & pos, t, self.first_pos)
        self.first_rate = np.where(np.isnan(self.first_rate) & rate, t, self.first_rate)

    def any(self):
        """(n,) True where any actuator saturated in position or rate."""
        return (self.pos_time > 0).any(axis=1) | (self.rate_time > 0).any(axis=1)

    def summary(self, i=0):
        return {nm: {"position_s": float(self.pos_time[i, j]),
                     "rate_s": float(self.rate_time[i, j]),
                     "first_position_t": float(self.first_pos[i, j]),
                     "first_rate_t": float(self.first_rate[i, j])}
                for j, nm in enumerate(self.names)}


# ------------------------------------------------------------------ model
class Dynamics6DOF:
    def __init__(self, cfg=None, drag=True, side_force=True):
        self.cfg = cfg or Config()
        d = derived(self.cfg)
        self.S = d["wing_area"][0]
        self.b = self.cfg.airframe.span
        self.c = d["chord"][0]
        self.k_ind = d["k_induced"][0]
        self.cdp = d["C_D_p"][0]
        self.alpha0 = d["stall_alpha0"][0]
        Jx, Jy, Jz, Jxz = (d[n][0] for n in ("Jx", "Jy", "Jz", "Jxz"))
        self.J = (Jx, Jy, Jz, Jxz)
        G = Jx * Jz - Jxz ** 2
        self.G = dict(
            g1=Jxz * (Jx - Jy + Jz) / G, g2=(Jz * (Jz - Jy) + Jxz ** 2) / G,
            g3=Jz / G, g4=Jxz / G, g5=(Jz - Jx) / Jy, g6=Jxz / Jy,
            g7=((Jx - Jy) * Jx + Jxz ** 2) / G, g8=Jx / G)
        pr = self.cfg.propulsion
        self.p_max = self.cfg.airframe.power_max
        self.lapse = pr.lapse_exponent
        self.eta = pr.eta_prop
        self.bsfc = pr.bsfc
        self.rho0 = self.cfg.atmosphere.rho_0
        li = self.cfg.limits
        self.act_max = np.array([li.aileron_max, li.elevator_max, li.rudder_max, 1.0])
        self.act_min = np.array([-li.aileron_max, -li.elevator_max, -li.rudder_max, 0.0])
        self.act_rate = np.array([li.surface_rate_max] * 3 + [li.throttle_rate_max])
        self.tau = li.servo_tau
        self.drag = drag
        self.side_force = side_force
        self.va_floor = self.cfg.sixdof.va_floor
        self.mass0 = self.cfg.airframe.mass_mtow   # scalar or (n,) array

    # -------------------------------------------------------- atmosphere
    def rho(self, h):
        a = self.cfg.atmosphere
        T = a.T_0 - a.lapse_rate * h
        return a.rho_0 * (T / a.T_0) ** (G0 / (287.053 * a.lapse_rate) - 1.0)

    def p_thrust(self, rho):
        """Thrust power available at full throttle (W): P_max sigma^n eta."""
        return self.p_max * (rho / self.rho0) ** self.lapse * self.eta

    def mass(self, x):
        return self.mass0 - x[:, IDX["fuel"]]

    # -------------------------------------------------------- aerodynamics
    def air_data(self, x, wind_ned, gust_b):
        R = rot_body_to_ned(x[:, IDX["quat"]])
        w_b = np.einsum("nji,nj->ni", R, np.broadcast_to(wind_ned, (len(x), 3))) + gust_b
        vr = x[:, IDX["vel"]] - w_b
        Va = np.linalg.norm(vr, axis=1)
        alpha = np.arctan2(vr[:, 2], vr[:, 0])
        beta = np.arcsin(np.clip(vr[:, 1] / np.maximum(Va, 1e-6), -1.0, 1.0))
        return R, Va, alpha, beta

    def forces_moments(self, x, wind_ned, gust_b):
        ae = self.cfg.aero
        R, Va, alpha, beta = self.air_data(x, wind_ned, gust_b)
        p, q, r = x[:, 10], x[:, 11], x[:, 12]
        da, de, dr, thr = x[:, 13], x[:, 14], x[:, 15], x[:, 16]
        h = -x[:, 2]
        rho = self.rho(h)
        qbar = 0.5 * rho * Va * Va
        Vs = np.maximum(Va, self.va_floor)
        cq = self.c / (2 * Vs)
        bq = self.b / (2 * Vs)
        CL_a, sig = blended_lift(ae, alpha, self.alpha0)
        CL_rest = ae.C_L_q * cq * q + ae.C_L_delta_e * de
        CL = CL_a + CL_rest
        if self.drag:
            CL_lin = ae.C_L_0 + ae.C_L_alpha * alpha + CL_rest
            CD = self.cdp + self.k_ind * ((1 - sig) * CL ** 2 + sig * CL_lin ** 2)
        else:
            CD = np.zeros_like(CL)
        if self.side_force:
            CY = ae.C_Y_beta * beta + ae.C_Y_delta_a * da + ae.C_Y_delta_r * dr
        else:
            CY = np.zeros_like(CL)
        Cl = (ae.C_ell_beta * beta + ae.C_ell_p * bq * p + ae.C_ell_r * bq * r
              + ae.C_ell_delta_a * da + ae.C_ell_delta_r * dr)
        Cm = ae.C_m_0 + ae.C_m_alpha * alpha + ae.C_m_q * cq * q + ae.C_m_delta_e * de
        Cn = (ae.C_n_beta * beta + ae.C_n_p * bq * p + ae.C_n_r * bq * r
              + ae.C_n_delta_a * da + ae.C_n_delta_r * dr)
        ca, sa = np.cos(alpha), np.sin(alpha)
        qS = qbar * self.S
        P_th = self.p_thrust(rho)
        T = thr * P_th / Vs
        m = self.mass(x)
        g_b = R[:, 2, :] * (m * G0)[:, None]
        F = np.empty((len(x), 3))
        F[:, 0] = qS * (-CD * ca + CL * sa) + T
        F[:, 1] = qS * CY
        F[:, 2] = qS * (-CD * sa - CL * ca)
        aero_z = F[:, 2].copy()
        F += g_b
        M = np.stack([qS * self.b * Cl, qS * self.c * Cm, qS * self.b * Cn], axis=1)
        aux = dict(Va=Va, alpha=alpha, beta=beta, CL=CL, CD=CD, qbar=qbar, rho=rho,
                   thrust=T, mass=m, n_z=-aero_z / (m * G0),
                   fuel_flow=thr * P_th / self.eta * self.bsfc, R=R)
        return F, M, aux

    # -------------------------------------------------------- derivatives
    def actuator_rates(self, act, cmd):
        cmd_c = np.clip(cmd, self.act_min, self.act_max)
        raw = (cmd_c - act) / self.tau
        rate = np.clip(raw, -self.act_rate, self.act_rate)
        return rate, cmd_c, raw

    def deriv(self, x, cmd, wind_ned, gust_b, fm=None):
        F, M, aux = fm if fm is not None else self.forces_moments(x, wind_ned, gust_b)
        G = self.G
        u, v, w = x[:, 3], x[:, 4], x[:, 5]
        e = x[:, IDX["quat"]]
        p, q, r = x[:, 10], x[:, 11], x[:, 12]
        m = aux["mass"]
        dx = np.empty_like(x)
        dx[:, 0:3] = np.einsum("nij,nj->ni", aux["R"], x[:, IDX["vel"]])
        dx[:, 3] = r * v - q * w + F[:, 0] / m
        dx[:, 4] = p * w - r * u + F[:, 1] / m
        dx[:, 5] = q * u - p * v + F[:, 2] / m
        e0, e1, e2, e3 = e[:, 0], e[:, 1], e[:, 2], e[:, 3]
        dx[:, 6] = 0.5 * (-p * e1 - q * e2 - r * e3)
        dx[:, 7] = 0.5 * (p * e0 + r * e2 - q * e3)
        dx[:, 8] = 0.5 * (q * e0 - r * e1 + p * e3)
        dx[:, 9] = 0.5 * (r * e0 + q * e1 - p * e2)
        L, Mm, N = M[:, 0], M[:, 1], M[:, 2]
        Jy = self.J[1]
        dx[:, 10] = G["g1"] * p * q - G["g2"] * q * r + G["g3"] * L + G["g4"] * N
        dx[:, 11] = G["g5"] * p * r - G["g6"] * (p * p - r * r) + Mm / Jy
        dx[:, 12] = G["g7"] * p * q - G["g1"] * q * r + G["g4"] * L + G["g8"] * N
        rate, _, _ = self.actuator_rates(x[:, IDX["act"]], cmd)
        dx[:, IDX["act"]] = rate
        dx[:, 17] = aux["fuel_flow"]
        return dx, aux

    def step(self, x, cmd, wind_ned, gust_b, dt, t=0.0, log=None, fm=None):
        """One RK4 step with commands and gust held over the step. `fm` may
        carry forces_moments(x, ...) already computed for the autopilot.
        Returns (x_new, aux at the start of the step)."""
        if log is not None:
            _, cmd_c, raw = self.actuator_rates(x[:, IDX["act"]], cmd)
            pos = np.abs(cmd - cmd_c) > 1e-12
            rate = np.abs(raw) > self.act_rate * (1 + 1e-9)
            log.record(t, dt, pos, rate)
        k1, aux = self.deriv(x, cmd, wind_ned, gust_b, fm)
        k2, _ = self.deriv(x + 0.5 * dt * k1, cmd, wind_ned, gust_b)
        k3, _ = self.deriv(x + 0.5 * dt * k2, cmd, wind_ned, gust_b)
        k4, _ = self.deriv(x + dt * k3, cmd, wind_ned, gust_b)
        xn = x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        e = xn[:, IDX["quat"]]
        xn[:, IDX["quat"]] = e / np.linalg.norm(e, axis=1, keepdims=True)
        xn[:, IDX["act"]] = np.clip(xn[:, IDX["act"]], self.act_min, self.act_max)
        return xn, aux

    # -------------------------------------------------------- states
    def state(self, n=1, *, Va, alpha=0.0, beta=0.0, phi=0.0, theta=None, psi_ned=0.0,
              h=None, rates=(0.0, 0.0, 0.0), act=(0.0, 0.0, 0.0, 0.5), pn=0.0, pe=0.0):
        """Build (n, 18) states from flight variables (still air)."""
        h = self.cfg.atmosphere.altitude if h is None else h
        theta = alpha if theta is None else theta
        x = np.zeros((n, NX))
        x[:, 0], x[:, 1], x[:, 2] = pn, pe, -h
        x[:, 3] = Va * np.cos(alpha) * np.cos(beta)
        x[:, 4] = Va * np.sin(beta)
        x[:, 5] = Va * np.sin(alpha) * np.cos(beta)
        x[:, 6:10] = quat_from_euler(np.full(n, phi), np.full(n, theta), np.full(n, psi_ned))
        x[:, 10:13] = rates
        x[:, 13:17] = act
        return x

    def trim_level(self, Va, mass=None, h=None):
        """Wings-level, constant-altitude trim in still air: solve
        (alpha, de, thr) for udot = wdot = qdot = 0 with theta = alpha.
        Returns dict(alpha, de, thr, x, residual)."""
        from scipy.optimize import least_squares
        mass = self.mass0 if mass is None else mass
        saved = self.mass0
        self.mass0 = mass

        def build(z):
            a, de, thr = z
            return self.state(1, Va=Va, alpha=a, h=h, act=(0.0, de, 0.0, thr))

        def res(z):
            x = build(z)
            dx, _ = self.deriv(x, x[:, IDX["act"]], np.zeros(3), np.zeros((1, 3)))
            return np.array([dx[0, 3], dx[0, 5], dx[0, 11] * 10.0])

        try:
            sol = least_squares(res, [0.05, -0.05, 0.6], xtol=1e-14, ftol=1e-14, gtol=1e-14)
        finally:
            self.mass0 = saved
        a, de, thr = sol.x
        return dict(alpha=a, de=de, thr=thr, x=build(sol.x),
                    residual=float(np.max(np.abs(sol.fun))), mass=mass, Va=Va)

    def energy(self, x):
        """Translational energy per run: kinetic of the CG plus potential (J)."""
        m = self.mass(x)
        v2 = np.sum(x[:, IDX["vel"]] ** 2, axis=1)
        return 0.5 * m * v2 + m * G0 * (-x[:, 2])

    def rotational_energy(self, x):
        Jx, Jy, Jz, Jxz = self.J
        p, q, r = x[:, 10], x[:, 11], x[:, 12]
        return 0.5 * (Jx * p * p + Jy * q * q + Jz * r * r) - Jxz * p * r

    def angular_momentum_ned(self, x):
        Jx, Jy, Jz, Jxz = self.J
        p, q, r = x[:, 10], x[:, 11], x[:, 12]
        Hb = np.stack([Jx * p - Jxz * r, Jy * q, Jz * r - Jxz * p], axis=1)
        R = rot_body_to_ned(x[:, IDX["quat"]])
        return np.einsum("nij,nj->ni", R, Hb)
