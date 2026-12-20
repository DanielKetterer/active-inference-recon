"""N4: IG_search and U_confirm for planned sweeps (model sec. 6, sec. 11 s).

A Sweep is about 44 camera looks on overlapping ground. For each cell the
plan's looks touch, the terms are

    IG_search,c = I(S_c; O_1..T)          (mutual information, nats)
    U_confirm,c = P(cell c's posterior crosses confirm_threshold)
    U_detect,c  = P(target in c and at least one look detects it)
                = sum_j q_j (1 - prod_t (1 - Pd f_jt))   (sec. 11 ad, exact)

where S_c is the cell's categorical state (absent, or one of K^2
sub-cells, sec. 5.2) and O_t the plan's reports. Looks are conditionally
independent given S_c, with the N3 channel
    P(detect | target in sub-cell j) = f_jt Pd + (1 - f_jt) Pfa,
    P(detect | absent) = Pfa,
and the report is treated per cell (the independence approximation N3
already states).

With at most mission.exact_looks informative looks on a cell, all 2^T
outcomes are enumerated. Beyond that, the information is estimated as the
expected log-likelihood ratio E_s E_o|s [ln p(o|s) - ln p(o)] over
scrambled Sobol draws, stratified over states, with a fixed seed (common
random numbers, so plans are compared on the same draws). Against an
8192-sample reference, 1024 Sobol points err by 1 to 3% on full sweeps;
plain Monte Carlo at 256 erred by 3 to 9% (40% on one unlucky seed), and
H(O) - H(O|S) on the same draws was biased low for small information.

Coverage f_jt comes from calm-air sweep templates: the Sweep law flown with
no wind from its approach point, looks every camera_look_interval while the
camera is on. One template per approach direction d and per position-sigma
bucket (isotropic belief, sigma doubling from sigma_bucket_min), computed
with `SearchMap.coverage`. Bucket -1 is a perfectly known position (the
certainty-equivalent baseline).
"""

import math
from functools import lru_cache

import numpy as np

from config import Config
from estimation.search_map import SearchMap
from mission.guidance import MapCtx, Primitive, SWEEP

N_BUCKETS = 10


def bucket_sigma(i, cfg):
    return 0.0 if i < 0 else cfg.mission.sigma_bucket_min * 2.0 ** i


def bucket_of(P_xy, cfg):
    """Nearest bucket (in log) to the geometric-mean sigma of P_xy."""
    det = max(np.linalg.det(P_xy), 0.0)
    sig = det ** 0.25
    s0 = cfg.mission.sigma_bucket_min
    if sig <= s0:
        return 0
    return int(min(N_BUCKETS - 1, round(math.log2(sig / s0))))


def _template_looks(cfg, d):
    """Look positions of the Sweep law in calm air, relative to the swept
    cell's centre, for approach direction d (+1 from the south)."""
    n, cell = cfg.scenario.cells, cfg.scenario.area / cfg.scenario.cells
    known = {"cell": cell, "area": cfg.scenario.area, "base": (0.0, 0.0), "jammed": [],
             "threats": [], "landmarks": [], "fuel_budget": 1.0, "flow_dropout": 0.0}
    ctx = MapCtx(known, cfg)
    c = n // 2
    cx, cy = ctx.center(c, c)
    m = cfg.mission
    # start where a Transit arriving at the centre leaves the aircraft: on
    # the far side of the first lane's direction, heading against it
    x, y = cx, cy + d * 0.8 * m.arrive_radius
    psi = -d * math.pi / 2
    prim = Primitive(SWEEP, ctx, x, y, psi)
    assert prim.d == d
    V = cfg.airframe.v_cruise
    dt, phi, t, next_look = 0.1, 0.0, 0.0, 0.0
    a_phi = 1.0 - math.exp(-dt / cfg.limits.tau_phi)
    looks = []
    while t < 900.0:
        _T_LAST[d] = t
        phi_c, cam, done = prim.command(x, y, psi)
        if done:
            break
        if cam and t + 1e-9 >= next_look:
            looks.append((x - cx, y - cy))
            next_look = t + cfg.sensors.camera_look_interval
        psi_dot = 9.80665 * math.tan(phi) / V
        x += V * math.cos(psi) * dt
        y += V * math.sin(psi) * dt
        psi += psi_dot * dt
        phi += (phi_c - phi) * a_phi
        t += dt
    return np.array(looks)


_T_LAST = {}


@lru_cache(maxsize=None)
def template(d, bucket, cfg_key=None):
    """{(dc, dr): f (T, K, K)} for the cells a template sweep touches, keyed
    by offset from the swept cell. Cells whose coverage never reaches 1e-3
    on any sub-cell are dropped (their information is negligible)."""
    cfg = _CFG.get(cfg_key) or Config()
    looks = _template_looks(cfg, d)
    n, cell = cfg.scenario.cells, cfg.scenario.area / cfg.scenario.cells
    sm = SearchMap(np.full((n, n), 0.1), cell, cfg)
    c = n // 2
    cx, cy = (c + 0.5) * cell, (c + 0.5) * cell
    sig = bucket_sigma(bucket, cfg)
    P = sig * sig * np.eye(2)
    K = sm.K
    acc = {}
    for t, (ox, oy) in enumerate(looks):
        r0, c0, f = sm.coverage((cx + ox, cy + oy), P)
        if f.size == 0:
            continue
        nr, nc = f.shape[0] // K, f.shape[1] // K
        for i in range(nr):
            for j in range(nc):
                blk = f[i * K:(i + 1) * K, j * K:(j + 1) * K]
                if blk.max() > 0:
                    acc.setdefault((c0 + j - c, r0 + i - c), {})[t] = blk
    out = {}
    T = len(looks)
    for key, d_t in acc.items():
        F = np.zeros((T, K, K))
        for t, blk in d_t.items():
            F[t] = blk
        if F.max() >= 1e-3:
            out[key] = F
    return out


_CFG = {}


def register_cfg(cfg):
    """Templates are cached per config; returns the key to pass."""
    key = id(cfg)
    _CFG[key] = cfg
    return key


# ------------------------------------------------------------ cell terms
def _channel(q, F, pd, pfa):
    """States' detection probabilities per look, grouped. q (1 + K^2,) with
    q[0] = absent; F (T, K, K). Looks that cannot touch the cell are
    dropped. Returns weights w (S,), L (S, T), and the absent group index."""
    T = F.shape[0]
    f = F.reshape(T, -1).T                                  # (K^2, T)
    keep = f.max(axis=0) > 1e-12
    f = f[:, keep]
    l = f * pd + (1 - f) * pfa
    rows = np.vstack([np.full((1, f.shape[1]), pfa), l])     # absent first
    # group identical rows (sub-cells no look reaches behave like "absent")
    key = np.round(rows, 14)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    w = np.zeros(len(uniq))
    np.add.at(w, inv.ravel(), q)
    absent_grp = int(inv.ravel()[0])
    return w, uniq, absent_grp, q[0]


def _h(p):
    p = np.clip(p, 1e-300, 1 - 1e-16)
    return -(p * np.log(p) + (1 - p) * np.log1p(-p))


def _post_absent(loglik, logw, q_abs_grp_index, q_abs):
    """Posterior of 'absent' from per-group log-likelihoods: the absent state
    sits in its group, sharing that group's likelihood."""
    lp = loglik + logw
    mx = lp.max(axis=1, keepdims=True)
    logZ = (mx + np.log(np.exp(lp - mx).sum(axis=1, keepdims=True)))[:, 0]
    return np.exp(math.log(max(q_abs, 1e-300)) + loglik[:, q_abs_grp_index] - logZ), logZ


@lru_cache(maxsize=None)
def _sobol(T, M, seed=12345):
    """Fixed scrambled Sobol draws: the common random numbers."""
    from scipy.stats import qmc
    return qmc.Sobol(T, scramble=True, seed=seed).random(M)


def cell_terms(q, F, cfg):
    """(IG, P_cross) for one cell: exact enumeration when at most
    mission.exact_looks looks reach it, else Monte Carlo (sec. 11 s)."""
    T = int((F.reshape(F.shape[0], -1).max(axis=1) > 1e-12).sum())
    if T <= cfg.mission.exact_looks:
        return exact_terms(q, F, cfg)
    return mc_terms(q, F, cfg)


_MCLIB = None


def _mclib():
    """Compile mission/_mc.c once and load it; None without a compiler (the
    numpy version is then used). Same pattern as guidance._lib."""
    global _MCLIB
    if _MCLIB is not None:
        return _MCLIB or None
    import ctypes
    import os
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, "_mc.c")
    so = os.path.join(here, "_build", "_mc.so")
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
        _MCLIB = False
        return None
    P = ctypes.POINTER(ctypes.c_double)
    lib.mc_terms.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, ctypes.c_int,
                             ctypes.c_double, P, ctypes.c_double, ctypes.c_int, P, P]
    lib.mc_terms.restype = None
    _MCLIB = lib
    return lib


def mc_terms(q, F, cfg, samples=None, seed=12345, U=None, use_c=True):
    """(IG, P_cross) for one cell, by quasi-Monte Carlo over outcome
    sequences (scrambled Sobol, fixed seed: common random numbers). The loop
    runs in C (mission/_mc.c) when a compiler is available; use_c=False
    forces the numpy version, which the tests compare against."""
    lib = _mclib() if use_c else None
    if lib is not None:
        import ctypes
        s = cfg.sensors
        w, L, ag, q_abs = _channel(q, F, s.camera_pd, s.camera_pfa)
        if L.shape[1] == 0:
            return 0.0, 0.0
        M = samples or cfg.mission.search_mc_samples
        S, T = L.shape
        Uc = _sobol(T, M, seed) if U is None else U[:, :T]
        Uc = np.ascontiguousarray(Uc, dtype=float)
        L = np.ascontiguousarray(L, dtype=float)
        w = np.ascontiguousarray(w, dtype=float)
        thr = cfg.mission.confirm_threshold
        already = int((1.0 - q_abs) >= thr)
        ig, cr = ctypes.c_double(), ctypes.c_double()
        D = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
        lib.mc_terms(S, T, M, D(w), D(L), int(ag), float(q_abs), D(Uc), float(thr), already,
                     ctypes.byref(ig), ctypes.byref(cr))
        return ig.value, cr.value
    s = cfg.sensors
    thr = cfg.mission.confirm_threshold
    w, L, ag, q_abs = _channel(q, F, s.camera_pd, s.camera_pfa)
    if L.shape[1] == 0:
        return 0.0, 0.0
    M = samples or cfg.mission.search_mc_samples
    T = L.shape[1]
    if U is None:
        U = _sobol(T, M, seed)
    else:
        U = U[:, :T]
    lnL, ln1L = np.log(L), np.log1p(-L)
    logw = np.log(np.maximum(w, 1e-300))
    # I(S; O) = E_s E_{o|s} [ln p(o | s) - ln p(o)]: the expected
    # log-likelihood ratio. Same draws as H(O) - H(O|S), but the two logs move
    # together sample by sample, so the variance is far lower when the
    # information is small next to the entropy of the reports.
    ig, cross = 0.0, 0.0
    already = (1.0 - q_abs) >= thr
    for g in range(len(w)):
        if w[g] <= 0:
            continue
        O = (U < L[g]).astype(float)                              # (M, T)
        loglik = O @ lnL.T + (1 - O) @ ln1L.T                     # (M, S)
        pa, logZ = _post_absent(loglik, logw, ag, q_abs)
        ig += w[g] * float((loglik[:, g] - logZ).mean())
        if not already:
            cross += w[g] * float(((1 - pa) >= thr).mean())
    return max(ig, 0.0), cross


def exact_terms(q, F, cfg):
    """(IG, P_cross) by enumerating all 2^T outcomes (tests; T <= ~16)."""
    s = cfg.sensors
    thr = cfg.mission.confirm_threshold
    w, L, ag, q_abs = _channel(q, F, s.camera_pd, s.camera_pfa)
    T = L.shape[1]
    if T == 0:
        return 0.0, 0.0
    O = ((np.arange(2 ** T)[:, None] >> np.arange(T)) & 1).astype(float)
    loglik = O @ np.log(L).T + (1 - O) @ np.log1p(-L).T           # (2^T, S)
    logw = np.log(np.maximum(w, 1e-300))
    pa, logZ = _post_absent(loglik, logw, ag, q_abs)
    pO = np.exp(logZ)
    HO = float(-(pO * logZ).sum())
    cond = float((w * _h(L).sum(axis=1)).sum())
    cross = 0.0 if (1 - q_abs) >= thr else float(pO[(1 - pa) >= thr].sum())
    return HO - cond, cross


def detect_mass(q, F, pd):
    """Expected probability mass found in one cell (sec. 11 ad): the chance
    that the target is in the cell and at least one of the looks F (T, K, K)
    detects it. False alarms find nothing. Exact."""
    f = F.reshape(F.shape[0], -1)                          # (T, K^2)
    miss = np.prod(1.0 - pd * f, axis=0)                   # (K^2,)
    return float((q[1:] * (1.0 - miss)).sum())


class SearchTerms:
    """Plan-level IG_search and U_confirm from the agent's current map,
    with a cache keyed by the cell's belief and the looks on it."""

    def __init__(self, smap, cfg=None):
        self.cfg = cfg or Config()
        self.smap = smap
        self.key = register_cfg(self.cfg)
        self.cache = {}
        self.n = smap.n
        self.K = smap.K

    def cell_q(self, c, r):
        K = self.K
        sub = self.smap.Q[r * K:(r + 1) * K, c * K:(c + 1) * K]
        return np.concatenate([[1.0 - sub.sum()], sub.ravel()])

    def cell_u(self, c, r):
        """[0, U_j...]: the undetected mass (sec. 11 aj); presence when
        mission.detect_new_only is False (ad as first built)."""
        if not self.cfg.mission.detect_new_only:
            return self.cell_q(c, r)
        K = self.K
        sub = self.smap.U[r * K:(r + 1) * K, c * K:(c + 1) * K]
        return np.concatenate([[0.0], sub.ravel()])

    def cell_value(self, c, r, bucket):
        """(IG, P_cross, mass found) of one Sweep of cell (c, r) on that cell
        alone (V_togo)."""
        q, u = self.cell_q(c, r), self.cell_u(c, r)
        key = ("one", q.tobytes(), u.tobytes(), bucket)
        if key not in self.cache:
            F = template(1, bucket, self.key)[(0, 0)]
            self.cache[key] = (*cell_terms(q, F, self.cfg),
                               detect_mass(u, F, self.cfg.sensors.camera_pd))
        return self.cache[key]

    def plan_terms(self, sweeps):
        """sweeps: list of ((c, r), d, bucket). Returns (IG_search,
        E[#crossings], expected mass found)."""
        if not sweeps:
            return 0.0, 0.0, 0.0
        per_cell = {}
        for (c, r), d, bucket in sweeps:
            for (dc, dr), F in template(d, bucket, self.key).items():
                cc, rr = c + dc, r + dr
                if 0 <= cc < self.n and 0 <= rr < self.n:
                    per_cell.setdefault((cc, rr), []).append((d, bucket, dc, dr))
        ig, cross, found = 0.0, 0.0, 0.0
        for (cc, rr), looks in per_cell.items():
            q, u = self.cell_q(cc, rr), self.cell_u(cc, rr)
            key = (q.tobytes(), u.tobytes(), tuple(looks))
            if key not in self.cache:
                F = np.concatenate([template(d, b, self.key)[(dc, dr)]
                                    for d, b, dc, dr in looks])
                self.cache[key] = (*cell_terms(q, F, self.cfg),
                                   detect_mass(u, F, self.cfg.sensors.camera_pd))
            a, b, fd = self.cache[key]
            ig += a
            cross += b
            found += fd
        return ig, cross, found
