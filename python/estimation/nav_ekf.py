"""N2: the navigation EKF (mathematical_model.md sec. 5.1).

State m = [x, y, w'_x, w'_y, b, k, g'_x, g'_y]:
    position (world frame), the steady wind, heading bias
    (psi_meas = psi + b), airspeed scale (V_meas = (1 + k) V), and the gust.

The wind and gust are held in the heading sensor's frame:
w' = R(b) w, g' = R(b) g. Then optical flow, which is ground velocity in
the body frame, reads

    flow = R(-psi_meas) (V_hat u(psi_meas) + w' + g')

and does not involve b at all. R1 showed flow cannot see b. With the wind
held in the world frame, the EKF's Jacobians, re-linearized as the wind
estimate moved, still let flow "learn" b: 500x spurious information over
10 min of flow-only flight (N2 finding, the classic EKF
spurious-observability failure). In this frame the invariance is exact, by
construction. GPS and landmarks are world-frame cues, so they see b
through R(-b). `wind_world()` converts back for display and scoring.

The spec's six navigation states are the first six. The two gust states
are a colored-noise model (first-order Gauss-Markov, std sigma_g of the
assumed turbulence, correlation time 0.75 L/V, which matches the Dryden
pair's average low-frequency power). They were added in N2 because treating
gusts as white noise made the filter 3x overconfident in wind.

The filter is written as pure functions of (m, P, inputs, params), so the
browser play mode (N6b) can port them and be checked against these outputs.
`NavEKF` is a thin stateful wrapper that also keeps the free-energy log.
"""

from dataclasses import dataclass
import math

import numpy as np

from config import Config, turbulence_sigma
from inference.free_energy import gaussian_vfe, gaussian_surprise

IX, IW, IB, IK, IG = slice(0, 2), slice(2, 4), 4, 5, slice(6, 8)
N = 8
NAV = slice(0, 6)            # the spec's six states


@dataclass(frozen=True)
class NavParams:
    sigma_V: float          # airspeed noise per sample
    sigma_psi: float        # heading noise per sample
    q_wind: float           # wind random-walk intensity (m^2/s^3)
    q_bias: float           # (rad^2/s)
    q_scale: float          # (1/s)
    sigma_gust: float
    T_gust: float
    gps_pos: float
    gps_vel: float
    flow_rel: float
    landmark: float
    init_pos: float
    init_wind: float
    init_bias: float        # std of the uniform prior on b
    init_scale: float       # std of the uniform prior on k

    @classmethod
    def from_config(cls, cfg=None):
        cfg = cfg or Config()
        s, n = cfg.sensors, cfg.nav
        return cls(sigma_V=s.airspeed_noise, sigma_psi=s.heading_noise,
                   q_wind=2 * n.wind_std ** 2 / n.wind_tau,
                   q_bias=n.bias_rw ** 2, q_scale=n.scale_rw ** 2,
                   sigma_gust=turbulence_sigma(cfg, n.turbulence_assumed),
                   T_gust=0.75 * cfg.atmosphere.dryden_L / cfg.airframe.v_cruise,
                   gps_pos=s.gps_pos_std, gps_vel=s.gps_vel_std,
                   flow_rel=s.flow_rel_std, landmark=s.landmark_std,
                   init_pos=n.init_pos_std, init_wind=n.init_wind_std,
                   init_bias=s.heading_bias_max / math.sqrt(3),
                   init_scale=s.airspeed_scale_max / math.sqrt(3))


def _u(a):
    return np.array([math.cos(a), math.sin(a)])


def _uperp(a):
    return np.array([-math.sin(a), math.cos(a)])


def _rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


# ------------------------------------------------------------------ prior
def initial(gps_pos, p: NavParams):
    m = np.zeros(N)
    m[IX] = gps_pos
    P = np.diag([p.init_pos ** 2, p.init_pos ** 2, p.init_wind ** 2, p.init_wind ** 2,
                 p.init_bias ** 2, p.init_scale ** 2, p.sigma_gust ** 2, p.sigma_gust ** 2])
    return m, P


def _drot_neg(b):
    """d R(-b) / d b."""
    c, s = math.cos(b), math.sin(b)
    return np.array([[-s, c], [-c, -s]])


def _vg_heading_frame(m, V_meas, psi_meas):
    """Ground velocity in the heading sensor's frame."""
    return V_meas / (1.0 + m[IK]) * _u(psi_meas) + m[IW] + m[IG]


# ------------------------------------------------------------- prediction
def predict(m, P, V_meas, psi_meas, dt, n_samples, p: NavParams):
    """Propagate over dt with the averaged air data and heading (n_samples
    readings averaged, so their noise variance falls by n_samples)."""
    b, k = m[IB], m[IK]
    Vh = V_meas / (1.0 + k)
    u, up = _u(psi_meas), _uperp(psi_meas)
    Rb = _rot(-b)
    vg_h = _vg_heading_frame(m, V_meas, psi_meas)
    a = math.exp(-dt / p.T_gust)
    m2 = m.copy()
    m2[IX] = m[IX] + dt * (Rb @ vg_h)
    m2[IG] = a * m[IG]
    F = np.eye(N)
    F[IX, IW] = dt * Rb
    F[IX, IG] = dt * Rb
    F[IX, IB] = dt * (_drot_neg(b) @ vg_h)
    F[IX, IK] = -dt * V_meas / (1.0 + k) ** 2 * (Rb @ u)
    F[IG, IG] = a * np.eye(2)
    G = dt * Rb @ np.column_stack([u / (1.0 + k), Vh * up])      # wrt (V_meas, psi_meas)
    Qin = np.diag([p.sigma_V ** 2, p.sigma_psi ** 2]) / max(n_samples, 1)
    Q = np.zeros((N, N))
    Q[IX, IX] = G @ Qin @ G.T
    Q[IW, IW] = p.q_wind * dt * np.eye(2)
    Q[IB, IB] = p.q_bias * dt
    Q[IK, IK] = p.q_scale * dt
    Q[IG, IG] = p.sigma_gust ** 2 * (1 - a * a) * np.eye(2)
    P2 = F @ P @ F.T + Q
    return m2, 0.5 * (P2 + P2.T)


# ------------------------------------------------------- measurement models
def h_gps_pos(m, V_meas=None, psi_meas=None):
    return m[IX].copy()


def H_gps_pos(m, V_meas=None, psi_meas=None):
    H = np.zeros((2, N))
    H[:, IX] = np.eye(2)
    return H


def h_gps_vel(m, V_meas, psi_meas):
    """World-frame ground velocity: R(-b) times the heading-frame one."""
    return _rot(-m[IB]) @ _vg_heading_frame(m, V_meas, psi_meas)


def H_gps_vel(m, V_meas, psi_meas):
    b, k = m[IB], m[IK]
    Rb = _rot(-b)
    H = np.zeros((2, N))
    H[:, IW] = Rb
    H[:, IG] = Rb
    H[:, IB] = _drot_neg(b) @ _vg_heading_frame(m, V_meas, psi_meas)
    H[:, IK] = -V_meas / (1.0 + k) ** 2 * (Rb @ _u(psi_meas))
    return H


def h_flow(m, V_meas, psi_meas):
    """Body-frame ground velocity: R(-psi_meas) times the heading-frame one.
    No b anywhere."""
    return _rot(-psi_meas) @ _vg_heading_frame(m, V_meas, psi_meas)


def H_flow(m, V_meas, psi_meas):
    k = m[IK]
    Rp = _rot(-psi_meas)
    H = np.zeros((2, N))
    H[:, IW] = Rp
    H[:, IG] = Rp
    H[:, IK] = [-V_meas / (1.0 + k) ** 2, 0.0]
    return H


h_landmark, H_landmark = h_gps_pos, H_gps_pos


def wind_world(m, P):
    """The steady wind in the world frame, w = R(-b) w', with its 2x2
    covariance (first order)."""
    b = m[IB]
    w = _rot(-b) @ m[IW]
    J = np.zeros((2, N))
    J[:, IW] = _rot(-b)
    J[:, IB] = _drot_neg(b) @ m[IW]
    return w, J @ P @ J.T


def to_heading_frame(b, v):
    """World-frame vector to the heading sensor's frame: R(b) v."""
    return _rot(b) @ np.asarray(v, float)


def R_of(kind, m, V_meas, psi_meas, p: NavParams):
    """Measurement noise, including the air-data and heading noise that
    enters velocity-type predictions."""
    if kind == "gps_pos":
        return p.gps_pos ** 2 * np.eye(2)
    if kind == "landmark":
        return p.landmark ** 2 * np.eye(2)
    k = m[IK]
    Vh = V_meas / (1.0 + k)
    u, up = _u(psi_meas), _uperp(psi_meas)
    if kind == "gps_vel":
        Gin = _rot(-m[IB]) @ np.column_stack([u / (1.0 + k), Vh * up])
        base = p.gps_vel ** 2 * np.eye(2)
    elif kind == "flow":
        c, s = math.cos(psi_meas), math.sin(psi_meas)
        dRp = np.array([[-s, c], [-c, -s]])            # d R(-psi) / d psi
        Gin = np.column_stack([np.array([1.0 / (1.0 + k), 0.0]),
                               dRp @ (m[IW] + m[IG])])
        base = (p.flow_rel * Vh) ** 2 * np.eye(2)
    else:
        raise ValueError(kind)
    return base + Gin @ np.diag([p.sigma_V ** 2, p.sigma_psi ** 2]) @ Gin.T


MODELS = {"gps_pos": (h_gps_pos, H_gps_pos), "gps_vel": (h_gps_vel, H_gps_vel),
          "flow": (h_flow, H_flow), "landmark": (h_landmark, H_landmark)}


def update(m, P, z, kind, V_meas, psi_meas, p: NavParams, V_lin=None, psi_lin=None):
    """One EKF update. Returns (m_post, P_post, record) where record holds
    the innovation, its covariance, and F, complexity, accuracy, surprise.

    The prediction h uses this instant's air data and heading (V_meas,
    psi_meas). The Jacobian and the input-noise part of R use (V_lin,
    psi_lin): readings independent of this instant's noise (the average
    from the previous prediction interval). Linearizing at the same noisy
    sample that sits in the innovation correlates gain and innovation, and
    that biased k and the along-track wind steadily, at a rate of about
    0.03 per 100 s in straight flight (found in N2)."""
    if V_lin is None:
        V_lin, psi_lin = V_meas, psi_meas
    h, Hf = MODELS[kind]
    H = Hf(m, V_lin, psi_lin)
    R = R_of(kind, m, V_lin, psi_lin, p)
    nu = np.asarray(z, float) - h(m, V_meas, psi_meas)
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T
    m2 = m + K @ nu
    I_KH = np.eye(N) - K @ H
    P2 = I_KH @ P @ I_KH.T + K @ R @ K.T         # Joseph form
    P2 = 0.5 * (P2 + P2.T)
    fe = gaussian_vfe(m2, P2, m, P, nu, H, R)
    fe["surprise"] = gaussian_surprise(nu, S)
    fe.update(kind=kind, innovation=nu, S=S, nis=float(nu @ np.linalg.solve(S, nu)))
    return m2, P2, fe


# ---------------------------------------------------------------- wrapper
class NavEKF:
    """Accumulates air data and heading between predictions, predicts up to
    each measurement time, and logs free energy per update."""

    def __init__(self, gps_pos, t0=0.0, cfg=None):
        self.cfg = cfg or Config()
        self.p = NavParams.from_config(self.cfg)
        self.m, self.P = initial(np.asarray(gps_pos, float), self.p)
        self.t = t0
        self._acc_V, self._acc_c, self._acc_s, self._n = 0.0, 0.0, 0.0, 0
        self._lin = None              # (V, psi) averaged over the last interval
        self.log = []                 # one record per update

    def add_inputs(self, V_meas, psi_meas):
        self._acc_V += V_meas
        self._acc_c += math.cos(psi_meas)
        self._acc_s += math.sin(psi_meas)
        self._n += 1
        if self._lin is None:
            self._lin = (V_meas, psi_meas)

    def predict_to(self, t):
        dt = t - self.t
        if dt <= 1e-12 or self._n == 0:
            self.t = max(self.t, t)
            return
        V = self._acc_V / self._n
        psi = math.atan2(self._acc_s, self._acc_c)
        self.m, self.P = predict(self.m, self.P, V, psi, dt, self._n, self.p)
        self._lin = (V, psi)
        self.t = t
        self._acc_V, self._acc_c, self._acc_s, self._n = 0.0, 0.0, 0.0, 0

    def update(self, t, z, kind, V_meas, psi_meas):
        self.predict_to(t)
        V_lin, psi_lin = self._lin if self._lin is not None else (V_meas, psi_meas)
        self.m, self.P, fe = update(self.m, self.P, z, kind, V_meas, psi_meas, self.p,
                                    V_lin, psi_lin)
        fe["t"] = t
        self.log.append(fe)
        return fe
