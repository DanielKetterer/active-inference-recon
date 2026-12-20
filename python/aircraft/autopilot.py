"""N7: inner-loop autopilot for the 6-DOF model (mathematical_model.md sec. 3.4).

Successive loop closure (Beard-McLain ch. 6), batched over runs. Gains come
from the model's own transfer-function coefficients at a design point
(cruise, closure mass, mission altitude) and the natural frequencies in
config.SixDOF, and are scheduled with dynamic pressure.

Loops:
    roll       aileron from bank error (PD on bank and roll rate, plus integral)
    sideslip   rudder holds beta = 0, with a washed-out yaw-rate damper
               (sec. 11 ar: needed for a coordinated turn)
    load       elevator tracks a commanded normal load factor n_c: the alpha
               that gives n_c from the lift model (plus an integral on n
               error), static elevator from moment balance at that alpha,
               and a PD on alpha and pitch rate designed on the short period.
               Every elevator mode below is a load-factor command, so the
               loop does not depend on bank (a pitch-attitude altitude hold
               went unstable in a 30 deg bank: elevator there also tightens
               the turn)
    altitude   n_c from a PID on altitude: commanded vertical acceleration
               turned into load factor through bank and pitch (sec. 11 ar:
               needed to hold the 3-DOF model's fixed altitude in a turn)
    pitch      n_c that turns the flight path toward a pitch target
    airspeed   throttle from airspeed error (PI) on low-passed measured airspeed
n_c is limited to [0, load_factor_max] and to the stall margin at the
current dynamic pressure and mass (C_L <= C_L_max / stall_margin^2).

A command is a dict of arrays or scalars:
    'phi'                      bank (rad), always
    one of 'h', 'theta', 'n'   altitude (m), pitch (rad) or load factor (g)
    one of 'V', 'throttle'     airspeed (m/s) or throttle (0..1)
The 3-DOF commands (bank, airspeed) map to {'phi', 'V', 'h'}.

Sensing: the autopilot closes on attitude, rates, altitude, sideslip and
normal load factor as the model computes them, and on measured airspeed
(1 + k) V_a, as the 3-DOF airspeed hold does (sec. 11 defaults). Inertial
and barometric errors are small against every decision here and are left
out (stated).
"""

import math

import numpy as np

from config import Config, G0
from aircraft.dynamics6dof import Dynamics6DOF, IDX, euler, SaturationLog


class Autopilot:
    def __init__(self, model, Va=None, mass=None, airspeed_scale=0.0):
        self.m = model
        cfg = model.cfg
        self.cfg = cfg
        sd = cfg.sixdof
        af = cfg.airframe
        Va = Va or af.v_cruise
        mass = mass or (af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity)
        self.k_air = airspeed_scale
        trim = model.trim_level(Va, mass)
        self.trim = trim
        rho = model.rho(cfg.atmosphere.altitude)
        self.q_design = 0.5 * rho * Va * Va
        ae = cfg.aero
        S, b, c = model.S, model.b, model.c
        G = model.G
        Jy = model.J[1]
        qd = self.q_design
        # roll: phi/da = a2 / (s (s + a1))
        Cpp = G["g3"] * ae.C_ell_p + G["g4"] * ae.C_n_p
        Cpda = G["g3"] * ae.C_ell_delta_a + G["g4"] * ae.C_n_delta_a
        a1 = -qd * S * b * Cpp * b / (2 * Va)
        a2 = qd * S * b * Cpda
        self.kp_phi = sd.roll_wn ** 2 / a2
        self.kd_phi = (2 * sd.roll_zeta * sd.roll_wn - a1) / a2
        self.ki_phi = sd.roll_ki * self.kp_phi
        self.roll_tf = (a1, a2)
        # short period: alpha/de ~ a3 / (s^2 + a1 s + a2)
        t1 = -qd * S * c * ae.C_m_q * c / (2 * Jy * Va)
        t2 = -qd * S * c * ae.C_m_alpha / Jy
        t3 = qd * S * c * ae.C_m_delta_e / Jy
        self.kp_a = (sd.pitch_wn ** 2 - t2) / t3
        self.kd_q = (2 * sd.pitch_zeta * sd.pitch_wn - t1) / t3
        self.pitch_tf = (t1, t2, t3)
        # airspeed: V/thr = aV2 / (s + aV1), from the model at the design point
        aV1, aV2 = self._speed_tf(Va, mass)
        self.kp_V = (2 * sd.speed_zeta * sd.speed_wn - aV1) / aV2
        self.ki_V = sd.speed_wn ** 2 / aV2
        self.speed_tf = (aV1, aV2)
        self.n = 0

    def _speed_tf(self, Va, mass):
        m = self.m
        saved = m.mass0
        m.mass0 = mass
        try:
            def accel(V, thr):
                x = m.state(1, Va=V, alpha=self.trim["alpha"],
                            act=(0.0, self.trim["de"], 0.0, thr))
                dx, _ = m.deriv(x, x[:, IDX["act"]], np.zeros(3), np.zeros((1, 3)))
                return dx[0, 3]
            dV = 0.5
            aV1 = -(accel(Va + dV, self.trim["thr"]) - accel(Va - dV, self.trim["thr"])) / (2 * dV)
            aV2 = (accel(Va, self.trim["thr"] + 0.05) - accel(Va, self.trim["thr"] - 0.05)) / 0.1
        finally:
            m.mass0 = saved
        return aV1, aV2

    # ------------------------------------------------------------ state
    def reset(self, x, aux):
        n = len(x)
        self.n = n
        phi, theta, _ = euler(x[:, IDX["quat"]])
        self.i_phi = np.zeros(n)
        self.i_beta = np.zeros(n)
        self.i_h = np.zeros(n)
        self.i_V = np.zeros(n)
        self.i_n = np.zeros(n)
        self.r_wash = x[:, 12].copy()        # washout filter state (low-passed r)
        self.V_filt = (1.0 + self.k_air) * aux["Va"].copy()

    def n_allow(self, aux):
        """Largest load factor inside the stall margin and the structural limit."""
        li = self.cfg.limits
        n_stall = aux["qbar"] * self.m.S * self.cfg.aero.C_L_max \
            / (li.stall_margin ** 2 * aux["mass"] * G0)
        return np.minimum(li.load_factor_max, n_stall)

    # ------------------------------------------------------------ control
    def command(self, x, aux, cmd, dt):
        sd = self.cfg.sixdof
        li = self.cfg.limits
        phi, theta, _ = euler(x[:, IDX["quat"]])
        p, q, r = x[:, 10], x[:, 11], x[:, 12]
        h = -x[:, 2]
        sched = self.q_design / np.maximum(aux["qbar"], 0.25 * self.q_design)
        Va_meas = (1.0 + self.k_air) * aux["Va"]
        self.V_filt = self.V_filt + (Va_meas - self.V_filt) * (dt / sd.speed_filter_tau)
        # roll
        e_phi = np.asarray(cmd["phi"], dtype=float) - phi
        near = np.abs(e_phi) < sd.roll_int_band          # conditional integration
        self.i_phi = np.clip(self.i_phi + np.where(near, e_phi, 0.0) * dt, -0.2, 0.2)
        da = sched * (self.kp_phi * e_phi - self.kd_phi * p + self.ki_phi * self.i_phi)
        # sideslip hold and yaw damper (positive rudder raises beta)
        beta = aux["beta"]
        self.i_beta = np.clip(self.i_beta + beta * dt, -0.2, 0.2)
        self.r_wash += (r - self.r_wash) * (dt / sd.yaw_washout)
        dr = sched * (-sd.beta_kp * beta - sd.beta_ki * self.i_beta
                      + sd.yaw_damper * (r - self.r_wash))
        # load-factor command source
        ae = self.cfg.aero
        m = aux["mass"]
        qS = np.maximum(aux["qbar"], 1.0) * self.m.S
        ct = np.cos(theta)
        cphi = np.maximum(np.cos(phi), 0.2)
        vel_ned = np.einsum("nij,nj->ni", aux["R"], x[:, 3:6])
        hdot = -vel_ned[:, 2]
        if "h" in cmd:
            e_h = np.asarray(cmd["h"], dtype=float) - h
            self.i_h = np.clip(self.i_h + e_h * dt, -200.0, 200.0)
            hdd = sd.alt_wn ** 2 * e_h - 2 * sd.alt_zeta * sd.alt_wn * hdot + sd.alt_ki * self.i_h
            n_c = (1.0 + hdd / G0) / (cphi * np.maximum(ct, 0.2))
        elif "theta" in cmd:
            gam = np.arcsin(np.clip(hdot / np.maximum(np.linalg.norm(vel_ned, axis=1), 1.0),
                                    -1, 1))
            gdot = sd.theta_k * (np.asarray(cmd["theta"], dtype=float) - theta)
            n_c = (np.cos(gam) + aux["Va"] * gdot / G0) / cphi
        elif "n" in cmd:
            n_c = np.broadcast_to(np.asarray(cmd["n"], dtype=float), phi.shape)
        else:
            raise ValueError("command needs one of h, theta, n")
        n_allow = self.n_allow(aux)
        self.last_bound = n_c >= n_allow          # the stall-margin or load limit bound
        n_c = np.clip(n_c, 0.0, n_allow)
        self.last_n_c = n_c
        # alpha for n_c from the linear lift (plus an integral on n error)
        e_n = n_c - aux["n_z"]
        self.i_n = np.clip(self.i_n + e_n * dt, -3.0, 3.0)
        de_now = x[:, 14]
        CL_c = n_c * m * G0 / qS
        a_c = (CL_c - ae.C_L_0 - ae.C_L_delta_e * de_now) / ae.C_L_alpha \
            + self.cfg.sixdof.load_ki * self.i_n
        de_ff = -(ae.C_m_0 + ae.C_m_alpha * a_c) / ae.C_m_delta_e
        de = de_ff + sched * (self.kp_a * (a_c - aux["alpha"]) - self.kd_q * q)
        # throttle
        if "V" in cmd:
            e_V = np.asarray(cmd["V"], dtype=float) - self.V_filt
            thr_unsat = self.trim["thr"] + self.kp_V * e_V + self.ki_V * self.i_V
            # integrate only while the throttle is not pinned (anti-windup)
            free = ((thr_unsat < 1.0) | (e_V < 0)) & ((thr_unsat > 0.0) | (e_V > 0))
            self.i_V = self.i_V + np.where(free, e_V * dt, 0.0)
            thr = self.trim["thr"] + self.kp_V * e_V + self.ki_V * self.i_V
        else:
            thr = np.broadcast_to(np.asarray(cmd["throttle"], dtype=float), phi.shape)
        return np.stack([da, de, dr, np.asarray(thr, dtype=float) * np.ones_like(da)], axis=1)


def from_3dof(phi_c, V_c, h):
    """A 3-DOF guidance command as a 6-DOF autopilot command. The 3-DOF
    heading runs counter-clockwise (config world frame), so its positive bank
    is a left turn; FRD positive bank is a right turn."""
    return {"phi": -np.asarray(phi_c, dtype=float), "V": V_c, "h": h}


# ---------------------------------------------------------------- flying
def fly(model, ap, x0, cmd_fn, T, dt=None, wind_ned=(0.0, 0.0, 0.0), gusts=None,
        log=None, every=1, t0=0.0):
    """Fly a batch for T seconds. cmd_fn(t, x, aux) -> autopilot command dict.
    gusts: an object with step() -> (n, 3) body gusts, or None for calm.
    Returns (x_final, history) where history holds every `every`-th step:
    t, x, Va, alpha, beta, n_z, fuel_flow, phi, theta, psi_ned."""
    dt = dt or model.cfg.sim.dt_6dof
    x = np.array(x0, dtype=float)
    n = len(x)
    wind_ned = np.asarray(wind_ned, dtype=float)
    steps = int(round(T / dt))
    hist = {k: [] for k in ("t", "x", "Va", "alpha", "beta", "n_z", "fuel_flow", "cmd")}
    gust = np.zeros((n, 3)) if gusts is None else gusts.step()
    fm = model.forces_moments(x, wind_ned, gust)
    if ap.n != n:
        ap.reset(x, fm[2])
    for k in range(steps + 1):
        t = t0 + k * dt
        aux = fm[2]
        cmd = cmd_fn(t, x, aux)
        u = ap.command(x, aux, cmd, dt)
        if k % every == 0:
            hist["t"].append(t)
            hist["x"].append(x.copy())
            for key in ("Va", "alpha", "beta", "n_z", "fuel_flow"):
                hist[key].append(aux[key].copy())
            hist["cmd"].append(u.copy())
        if k == steps:
            break
        x, _ = model.step(x, u, wind_ned, gust, dt, t=t, log=log, fm=fm)
        gust = np.zeros((n, 3)) if gusts is None else gusts.step()
        fm = model.forces_moments(x, wind_ned, gust)
    out = {k: np.array(v) for k, v in hist.items()}
    X = out["x"]
    phi, theta, psi = euler(X.reshape(-1, X.shape[-1])[:, IDX["quat"]])
    shp = X.shape[:2]
    out["phi"], out["theta"], out["psi_ned"] = (a.reshape(shp) for a in (phi, theta, psi))
    return x, out
