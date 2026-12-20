"""N4: the covariance rollout on the belief (model sec. 6, step 1), batched
over plan-tree nodes.

The mean is not updated on predicted observations ("the planner never
assumes it will be lucky"). The calibration means (w', b, k) therefore stay
at their current values, the gust mean decays, and the position mean
follows the planned path. P goes through the EKF prediction and through the
update for every measurement the path would get. Neither depends on the
measured values, and the Jacobians do not depend on position, so P is
exact for the linearized model given the measurement schedule.

The equations are `estimation/nav_ekf.py`'s, written for a batch axis.
Several measurements of one kind inside a planner step are applied as one
update with R / n. For n identical measurements with no prediction between
them that is exact, and the tier-1 test checks it against repeated
`nav_ekf.update` calls (sec. 11 u).

IG_nav (sec. 11 r, amended) is the net calibration information over the
node: (1/2) [ln det P_cal at the start - ln det P_cal at the end], on the
block (w', b, k). Summed over a plan it telescopes to the plan's net gain
(the D-optimal reading). With R0 (sec. 11 w) it is
(1/2) [ln det (P_cal,start + R0) - ln det (P_cal,end + R0)]: the exact
mutual information between the plan's observations and the calibration
state seen at resolution R0, z = s_cal + eps, eps ~ N(0, R0). R0 = 0 gives
the plain log-det. The per-step sum, (1/2) [ln det P_cal after
predict - ln det P_cal after updates] added over steps, is returned too as
a diagnostic: with GPS it keeps relearning the wind's random walk every
step and pays about 2 nats per plan forever, so it is not used (N4
finding).
"""

import math

import numpy as np

from estimation.nav_ekf import IX, IW, IB, IK, IG, N

CAL = slice(2, 6)


def _rot_b(a):
    """R(a) for a batch of angles: (B, 2, 2)."""
    c, s = np.cos(a), np.sin(a)
    return np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)


def _drot_neg(b):
    c, s = np.cos(b), np.sin(b)
    return np.stack([np.stack([-s, c], -1), np.stack([-c, -s], -1)], -2)


def _u(a):
    return np.stack([np.cos(a), np.sin(a)], -1)


def _uperp(a):
    return np.stack([-np.sin(a), np.cos(a)], -1)


def _mv(A, v):
    return np.einsum("bij,bj->bi", A, v)


def predict(m, P, V, psi, dt, n_in, p):
    """Batched nav_ekf.predict. m (B, 8), P (B, 8, 8); V, psi, dt, n_in (B,).
    Entries with dt == 0 are left unchanged."""
    b, k = m[:, IB], m[:, IK]
    Vh = V / (1.0 + k)
    u, up = _u(psi), _uperp(psi)
    Rb = _rot_b(-b)
    vg_h = Vh[:, None] * u + m[:, IW] + m[:, IG]
    a = np.exp(-dt / p.T_gust)
    B = len(dt)
    m2 = m.copy()
    m2[:, IX] = m[:, IX] + dt[:, None] * _mv(Rb, vg_h)
    m2[:, IG] = a[:, None] * m[:, IG]
    F = np.broadcast_to(np.eye(N), (B, N, N)).copy()
    F[:, IX, IW] = dt[:, None, None] * Rb
    F[:, IX, IG] = dt[:, None, None] * Rb
    F[:, IX, IB] = dt[:, None] * _mv(_drot_neg(b), vg_h)
    F[:, IX, IK] = -(dt * V / (1.0 + k) ** 2)[:, None] * _mv(Rb, u)
    F[:, IG, IG] = a[:, None, None] * np.eye(2)
    Gc = np.stack([u / (1.0 + k)[:, None], Vh[:, None] * up], -1)        # (B, 2, 2)
    G = dt[:, None, None] * (Rb @ Gc)
    nin = np.maximum(n_in, 1.0)
    Qin = np.zeros((B, 2, 2))
    Qin[:, 0, 0] = p.sigma_V ** 2 / nin
    Qin[:, 1, 1] = p.sigma_psi ** 2 / nin
    Q = np.zeros((B, N, N))
    Q[:, IX, IX] = G @ Qin @ np.swapaxes(G, 1, 2)
    Q[:, 2, 2] = Q[:, 3, 3] = p.q_wind * dt
    Q[:, IB, IB] = p.q_bias * dt
    Q[:, IK, IK] = p.q_scale * dt
    Q[:, 6, 6] = Q[:, 7, 7] = p.sigma_gust ** 2 * (1 - a * a)
    P2 = F @ P @ np.swapaxes(F, 1, 2) + Q
    return m2, 0.5 * (P2 + np.swapaxes(P2, 1, 2))


def _H_R(kind, m, V, psi, p):
    """Batched Jacobian and noise (nav_ekf.H_* and R_of)."""
    B = len(V)
    H = np.zeros((B, 2, N))
    k = m[:, IK]
    if kind in ("gps_pos", "landmark"):
        H[:, :, IX] = np.eye(2)
        s2 = p.gps_pos ** 2 if kind == "gps_pos" else p.landmark ** 2
        return H, np.broadcast_to(s2 * np.eye(2), (B, 2, 2)).copy()
    Vh = V / (1.0 + k)
    u, up = _u(psi), _uperp(psi)
    Gin_in = np.zeros((B, 2, 2))
    Gin_in[:, 0, 0] = p.sigma_V ** 2
    Gin_in[:, 1, 1] = p.sigma_psi ** 2
    if kind == "gps_vel":
        b = m[:, IB]
        Rb = _rot_b(-b)
        vg_h = Vh[:, None] * u + m[:, IW] + m[:, IG]
        H[:, :, IW] = Rb
        H[:, :, IG] = Rb
        H[:, :, IB] = _mv(_drot_neg(b), vg_h)
        H[:, :, IK] = -(V / (1.0 + k) ** 2)[:, None] * _mv(Rb, u)
        Gin = Rb @ np.stack([u / (1.0 + k)[:, None], Vh[:, None] * up], -1)
        base = p.gps_vel ** 2
        R = base * np.eye(2) + Gin @ Gin_in @ np.swapaxes(Gin, 1, 2)
        return H, R
    if kind == "flow":
        Rp = _rot_b(-psi)
        H[:, :, IW] = Rp
        H[:, :, IG] = Rp
        H[:, 0, IK] = -V / (1.0 + k) ** 2
        c, s = np.cos(psi), np.sin(psi)
        dRp = np.stack([np.stack([-s, c], -1), np.stack([-c, -s], -1)], -2)
        col0 = np.stack([1.0 / (1.0 + k), np.zeros(B)], -1)
        Gin = np.stack([col0, _mv(dRp, m[:, IW] + m[:, IG])], -1)
        R = ((p.flow_rel * Vh) ** 2)[:, None, None] * np.eye(2) \
            + Gin @ Gin_in @ np.swapaxes(Gin, 1, 2)
        return H, R
    raise ValueError(kind)


def update(m, P, kind, V, psi, n, p):
    """Batched covariance update for n measurements of `kind` (R / n), Joseph
    form as nav_ekf.update. Entries with n == 0 are unchanged. The mean is
    not updated (zero innovation)."""
    on = n > 0
    if not on.any():
        return P
    H, R = _H_R(kind, m, V, psi, p)
    R = R / np.where(on, n, 1.0)[:, None, None]
    Ht = np.swapaxes(H, 1, 2)
    S = H @ P @ Ht + R
    K = np.swapaxes(np.linalg.solve(S, H @ P), 1, 2)               # (B, 8, 2)
    I_KH = np.eye(N) - K @ H
    P2 = I_KH @ P @ np.swapaxes(I_KH, 1, 2) + K @ R @ np.swapaxes(K, 1, 2)
    P2 = 0.5 * (P2 + np.swapaxes(P2, 1, 2))
    return np.where(on[:, None, None], P2, P)


KINDS = (("gps_pos", 2), ("gps_vel", 3), ("flow", 4), ("landmark", 5))


def resolution(cfg):
    """R0 on (w'_x, w'_y, b, k): calibration errors that move the dead-
    reckoned position by mission.ig_drift_resolution over mission.ig_dwell
    (sec. 11 w)."""
    d, T = cfg.mission.ig_drift_resolution, cfg.mission.ig_dwell
    V = cfg.airframe.v_cruise
    s_w, s_a = d / T, d / (V * T)
    return np.diag([s_w ** 2, s_w ** 2, s_a ** 2, s_a ** 2])


_RLIB = None


def _rlib():
    """Compile mission/_rollout.c once and load it; None without a compiler
    (the numpy version is then used). Same pattern as guidance._lib."""
    global _RLIB
    if _RLIB is not None:
        return _RLIB or None
    import ctypes
    import os
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, "_rollout.c")
    so = os.path.join(here, "_build", "_rollout.so")
    try:
        if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(src):
            os.makedirs(os.path.dirname(so), exist_ok=True)
            tmp = so + f".{os.getpid()}.tmp"
            subprocess.run([os.environ.get("CC") or "gcc", "-O3", "-march=native", "-shared", "-fPIC"]
                           + (["-static-libgcc"] if os.name == "nt" else []) + ["-o", tmp,
                            src, "-lm"], check=True, capture_output=True)
            os.replace(tmp, so)
        lib = ctypes.CDLL(so)
    except (OSError, subprocess.CalledProcessError):
        _RLIB = False
        return None
    P = ctypes.POINTER(ctypes.c_double)
    lib.rollout.argtypes = [ctypes.c_int, ctypes.c_int, P, P, P, P, P, ctypes.c_double, P,
                            P, P, P, P, P]
    lib.rollout.restype = None
    _RLIB = lib
    return lib


def rollout(m0, P0, blocks, V_meas, p, samples_per_s=10.0, R0=None, use_c=True):
    """The covariance rollout: in C (mission/_rollout.c) when a compiler is
    available, else rollout_np. use_c=False forces numpy (tests)."""
    lib = _rlib() if use_c else None
    if lib is None or blocks.shape[2] < 6:
        return rollout_np(m0, P0, blocks, V_meas, p, samples_per_s, R0)
    import ctypes
    B, T = blocks.shape[0], blocks.shape[1]
    D = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
    c = lambda a: np.ascontiguousarray(a, dtype=float)
    m0, P0, V = c(m0), c(P0), c(np.broadcast_to(V_meas, (B,)))
    bl = np.zeros((B, T, 8))
    bl[:, :, :min(8, blocks.shape[2])] = blocks[:, :, :8]
    pr = c([p.sigma_V, p.sigma_psi, p.q_wind, p.q_bias, p.q_scale, p.sigma_gust, p.T_gust,
            p.gps_pos, p.gps_vel, p.flow_rel, p.landmark])
    R0 = c(np.zeros((4, 4)) if R0 is None else R0)
    P_end, m_end = np.empty((B, N, N)), np.empty((B, N))
    P_xy, ig, ig_s = np.empty((B, T, 2, 2)), np.empty(B), np.empty(B)
    lib.rollout(B, T, D(m0), D(P0), D(bl), D(V), D(pr), float(samples_per_s), D(R0),
                D(P_end), D(m_end), D(P_xy), D(ig), D(ig_s))
    return {"P_end": P_end, "m_end": m_end, "P_xy": P_xy, "ig_nav": ig, "ig_nav_step": ig_s}


def rollout_np(m0, P0, blocks, V_meas, p, samples_per_s=10.0, R0=None):
    """Roll a batch of beliefs through padded planner steps.

    m0 (B, 8), P0 (B, 8, 8), blocks (B, n_steps, 8) as from plan_path
    (dt == 0 marks padding), V_meas (B,) measured airspeed.

    Returns dict with:
        P_end (B, 8, 8), m_end (B, 8),
        P_xy (B, n_steps, 2, 2) after each step's updates,
        ig_nav (B,) net calibration information (sec. 11 r, amended),
        ig_nav_step (B,) the per-step sum (diagnostic)."""
    B, T = blocks.shape[0], blocks.shape[1]
    m, P = m0.copy(), P0.copy()
    P_xy = np.zeros((B, T, 2, 2))
    ig = np.zeros(B)
    R0 = np.zeros((4, 4)) if R0 is None else R0
    ld_start = np.linalg.slogdet(P[:, CAL, CAL] + R0)[1]
    for j in range(T):
        dt = blocks[:, j, 0]
        psi = blocks[:, j, 1]
        live = dt > 0
        if not live.any():
            P_xy[:, j:] = P[:, None, :2, :2]
            break
        m2, P2 = predict(m, P, V_meas, psi, dt, dt * samples_per_s, p)
        m = np.where(live[:, None], m2, m)
        P = np.where(live[:, None, None], P2, P)
        ld0 = np.linalg.slogdet(P[:, CAL, CAL])[1]
        for kind, col in KINDS:
            n = np.where(live, blocks[:, j, col], 0.0)
            P = update(m, P, kind, V_meas, psi, n, p)
        ig += np.where(live, 0.5 * (ld0 - np.linalg.slogdet(P[:, CAL, CAL])[1]), 0.0)
        P_xy[:, j] = P[:, :2, :2]
    net = 0.5 * (ld_start - np.linalg.slogdet(P[:, CAL, CAL] + R0)[1])
    return {"P_end": P, "m_end": m, "P_xy": P_xy, "ig_nav": net, "ig_nav_step": ig}
