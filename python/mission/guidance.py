"""N4: the 13 mission primitives (spec, Mission level).

One guidance law per primitive, written once and used twice:
  - the planner flies it on the planned mean (`plan_path`), and
  - the executor flies it on the belief (`mission/agent.py`).
So the planned path is the path the agent will try to fly, in expectation.

Every law reads only a navigation view (x, y, heading) plus the known map.
It never sees the truth. The executor passes the belief mean and the heading
estimate psi_meas - b_hat. The planner passes the planned mean.

Primitives:
    0..7  Transit to one of the 8 neighbouring cell centres (E, NE, N, ... SE)
    8     Sweep: a three-lane racetrack over the current cell, camera on
    9     Orbit: one full turn at mission.orbit_bank
    10    Landmark: fly to the nearest known landmark (fixes come on the way)
    11    Exit: fly to just outside the jammed zone the mean is in
    12    Return: fly to base; ends the mission
"""

import math

import numpy as np

from config import Config, G0
from world.zones import point_in_polygon

TRANSIT = tuple(range(8))
SWEEP, ORBIT, LANDMARK, EXIT, RETURN = 8, 9, 10, 11, 12
N_PRIM = 13
NAMES = ("Transit E", "Transit NE", "Transit N", "Transit NW", "Transit W", "Transit SW",
         "Transit S", "Transit SE", "Sweep", "Orbit", "Landmark", "Exit", "Return")
SHORT = ("E", "NE", "N", "NW", "W", "SW", "S", "SE", "Sw", "Or", "Lm", "Ex", "Rt")
DIRS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))


def wrap(a):
    return math.pi - (math.pi - a) % (2 * math.pi)


def goto_radius(cfg):
    """Turn radius at goto_bank and cruise airspeed (ruling al)."""
    return cfg.airframe.v_cruise ** 2 / (G0 * math.tan(cfg.mission.goto_bank))


def run_out(cfg, kind):
    """How far to fly wings level before turning back to a target that started
    inside a turning circle: 2 turn radii (ruling al), more for Return (co)."""
    return (cfg.mission.return_runout if kind == RETURN else 2.0) * goto_radius(cfg)


def _hold(psi, want, cap, gain=1.5):
    e = wrap(want - psi)
    return max(-cap, min(cap, gain * e))


class MapCtx:
    """The known map, as the agent receives it from Scenario.known()."""

    def __init__(self, known, cfg=None):
        self.cfg = cfg or Config()
        self.cell = float(known["cell"])
        self.n = int(round(known["area"] / self.cell))
        self.base = np.asarray(known["base"], float)
        self.jammed = [np.asarray(v, float) for v in known["jammed"]]
        self.threats = [(np.asarray(c, float), float(r)) for c, r in known["threats"]]
        self.landmarks = [np.asarray(p, float) for p in known["landmarks"]]
        self.budget = float(known["fuel_budget"])
        fd = known.get("flow_dropout")
        self.flow_dropout = self.cfg.sensors.flow_dropout if fd is None else float(fd)
        self.threat_c = (np.array([c for c, _ in self.threats]) if self.threats
                         else np.zeros((0, 2)))
        self.threat_r = np.array([r for _, r in self.threats])
        self.landmark_arr = (np.array(self.landmarks) if self.landmarks
                             else np.zeros((0, 2)))
        # fast paths for the planner's per-step checks
        self._jam = [(float(v[:, 0].min()), float(v[:, 0].max()), float(v[:, 1].min()),
                      float(v[:, 1].max()), [tuple(map(float, q)) for q in v])
                     for v in self.jammed]
        self._lm = [tuple(map(float, q)) for q in self.landmarks]

    def cell_of(self, x, y):
        c = min(self.n - 1, max(0, int(x // self.cell)))
        r = min(self.n - 1, max(0, int(y // self.cell)))
        return c, r

    def center(self, c, r):
        return ((c + 0.5) * self.cell, (r + 0.5) * self.cell)

    def jammed_at(self, x, y):
        for i, (x0, x1, y0, y1, verts) in enumerate(self._jam):
            if x0 <= x <= x1 and y0 <= y <= y1 and _pip(x, y, verts):
                return i
        return -1

    def near_landmark(self, x, y, rng_m):
        r2 = rng_m * rng_m
        for lx, ly in self._lm:
            if (lx - x) * (lx - x) + (ly - y) * (ly - y) <= r2:
                return True
        return False


def _pip(px, py, verts):
    """world.zones.point_in_polygon on a list of float tuples."""
    inside = False
    n = len(verts)
    x1, y1 = verts[-1]
    for i in range(n):
        x2, y2 = verts[i]
        if (y1 > py) != (y2 > py):
            if px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
        x1, y1 = x2, y2
    return inside


def _nearest_boundary(poly, x, y):
    best, bq = float("inf"), None
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ab = b - a
        t = max(0.0, min(1.0, ((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / (ab @ ab)))
        q = a + t * ab
        d = math.hypot(q[0] - x, q[1] - y)
        if d < best:
            best, bq = d, q
    return bq, best


class Primitive:
    """A primitive started from a navigation view. `feasible` is False when
    the primitive cannot apply here (pruned from the plan tree)."""

    def __init__(self, kind, ctx, x, y, psi):
        self.kind, self.ctx = kind, ctx
        m = ctx.cfg.mission
        self.feasible = True
        self.target = None
        self.camera = False
        self.terminal = kind == RETURN
        self.turned = 0.0
        self.prev_psi = psi
        self.extend = False                 # ruling al: running out
        self.pursue = False                 # ruling al: committed to pursuit
        if kind in TRANSIT:
            c, r = ctx.cell_of(x, y)
            dc, dr = DIRS[kind]
            c2, r2 = c + dc, r + dr
            if not (0 <= c2 < ctx.n and 0 <= r2 < ctx.n):
                self.feasible = False
            self.target = ctx.center(c2, r2)
        elif kind == SWEEP:
            c, r = ctx.cell_of(x, y)
            self.sweep_cell = (c, r)
            cx, cy = ctx.center(c, r)
            # first lane runs back toward the side the aircraft came from, so
            # the approach point lies ahead of an aircraft arriving at the centre
            d = 1 if y > cy else -1
            self.d = d
            o, ro = m.sweep_lane_offset, m.sweep_runout
            self.lanes = [(cx - d * o, d, cy + d * ro), (cx + d * o, -d, cy - d * ro),
                          (cx, d, cy + d * ro)]
            self.lane = -1                      # -1: approach
            self.target = (cx - d * o, cy - d * m.sweep_approach)
        elif kind == ORBIT:
            pass
        elif kind == LANDMARK:
            if len(ctx.landmark_arr) == 0:
                self.feasible = False
            else:
                d2 = ((ctx.landmark_arr - (x, y)) ** 2).sum(axis=1)
                i = int(np.argmin(d2))
                if math.sqrt(d2[i]) < m.landmark_min_dist:
                    self.feasible = False
                self.target = tuple(ctx.landmark_arr[i])
        elif kind == EXIT:
            z = ctx.jammed_at(x, y)
            if z < 0:
                self.feasible = False
            else:
                q, dist = _nearest_boundary(ctx.jammed[z], x, y)
                u = (q - (x, y)) / max(dist, 1e-9)
                self.target = tuple(q + m.exit_margin * u)
        elif kind == RETURN:
            self.target = tuple(ctx.base)
        else:
            raise ValueError(kind)

    def command(self, x, y, psi):
        """Bank command, camera on, done."""
        m = self.ctx.cfg.mission
        k = self.kind
        if k == ORBIT:
            self.turned += abs(wrap(psi - self.prev_psi))
            self.prev_psi = psi
            return m.orbit_bank, False, self.turned >= 2 * math.pi
        if k == SWEEP and self.lane >= 0:
            lx, d, y_end = self.lanes[self.lane]
            if d * (y - y_end) > 0:
                self.lane += 1
                if self.lane == len(self.lanes):
                    return 0.0, False, True
                lx, d, y_end = self.lanes[self.lane]
            want = d * math.pi / 2 + d * math.atan((x - lx) / 500.0)
            return _hold(psi, want, m.orbit_bank), True, False
        tx, ty = self.target
        dist = math.hypot(tx - x, ty - y)
        if dist < m.arrive_radius:
            if k == SWEEP:
                self.lane = 0
                return self.command(x, y, psi)
            return 0.0, False, True
        # Ruling al: pure pursuit at goto_bank locks into an orbit around a
        # target inside its turning circle (turn radius ~1.9 km against a
        # 400 m arrival radius). Wind drifts the orbit off; in still air it
        # never ends. So, decided once: if the target starts inside either
        # turning circle, fly wings level until it is two turn radii away
        # (then it is outside both circles), and only then pursue. Once
        # pursuing, do not recheck: an easing bank widens the turn and the
        # target can re-enter the nominal circle (revision after pilot 1001).
        # Backstop: a full signed turn while pursuing runs out again.
        R = goto_radius(self.ctx.cfg)
        self.turned += wrap(psi - self.prev_psi)    # signed: estimate jitter cancels
        self.prev_psi = psi
        if self.extend:
            if dist <= run_out(self.ctx.cfg, k):
                return 0.0, False, False
            self.extend, self.pursue, self.turned = False, True, 0.0
        elif not self.pursue:
            sn, cs = math.sin(psi), math.cos(psi)
            if (math.hypot(tx - (x - R * sn), ty - (y + R * cs)) < R or
                    math.hypot(tx - (x + R * sn), ty - (y - R * cs)) < R):
                self.extend = True
                return 0.0, False, False
            self.pursue, self.turned = True, 0.0
        elif abs(self.turned) >= 2 * math.pi:
            self.extend, self.pursue = True, False
            return 0.0, False, False
        want = math.atan2(ty - y, tx - x)
        return _hold(psi, want, m.goto_bank), False, False


class PlanState:
    """The planned mean at a node boundary."""
    __slots__ = ("x", "y", "psi", "phi", "fuel", "t")

    def __init__(self, x, y, psi, phi, fuel, t):
        self.x, self.y, self.psi, self.phi, self.fuel, self.t = x, y, psi, phi, fuel, t


class Path:
    """A planned primitive: samples every path_dt and per-step aggregates for
    the covariance rollout (sec. 6, step 1)."""
    __slots__ = ("kind", "feasible", "end", "duration", "blocks", "sweep", "fuel_used",
                 "xs", "ys")


def plan_path(kind, st, ctx, wind, V_hat, b_hat, fuel_flow, mass0):
    """Fly primitive `kind` from PlanState `st` on the mean: true-heading
    estimate psi, airspeed V_hat (= V_cmd / (1 + k_hat)), mean world wind.

    Returns a Path whose `blocks` is an array (n_blocks, 8):
        dt, psi_meas (circular mean), n_gps, n_gps_vel, n_flow, n_lmk, x_end, y_end
    with fractional measurement counts at the sensors' nominal rates
    (flow thinned by (1 - dropout) and absent above flow_max_bank)."""
    cfg = ctx.cfg
    m, s = cfg.mission, cfg.sensors
    prim = Primitive(kind, ctx, st.x, st.y, st.psi)
    p = Path()
    p.kind, p.feasible = kind, prim.feasible
    if not prim.feasible:
        return p
    dt = m.path_dt
    a_phi = 1.0 - math.exp(-dt / cfg.limits.tau_phi)
    wx, wy = wind
    x, y, psi, phi, fuel = st.x, st.y, st.psi, st.phi, st.fuel
    blk_T = m.covariance_step
    r_gps = dt * s.gps_rate
    r_gv = dt / cfg.nav.gps_vel_interval
    r_flow = dt / s.flow_interval * (1.0 - ctx.flow_dropout)
    r_lmk = dt / s.landmark_interval
    lrange, fcap = s.landmark_range, s.flow_max_bank
    blocks = []
    bt = bc = bs = bg = bv = bf = bl = 0.0
    bturn, tcap = 0.0, m.covariance_max_turn
    xs, ys = [x], [y]
    t, done = 0.0, False
    tmax = m.primitive_timeout
    while not done and t < tmax:
        phi_c, cam, done = prim.command(x, y, psi)
        if done:
            break
        # one step of the 3-DOF model on the mean (as Guidance3DOF.step)
        ff = fuel_flow(V_hat, phi, mass0 - fuel)
        psi_dot = G0 * math.tan(phi) / V_hat
        x += (V_hat * math.cos(psi) + wx) * dt
        y += (V_hat * math.sin(psi) + wy) * dt
        psi = wrap(psi + psi_dot * dt)
        bturn += abs(psi_dot * dt)
        phi += (phi_c - phi) * a_phi
        fuel += ff * dt
        t += dt
        xs.append(x)
        ys.append(y)
        # measurements this step would bring
        gps = ctx.jammed_at(x, y) < 0
        pm = psi + b_hat
        bt += dt
        bc += math.cos(pm)
        bs += math.sin(pm)
        if gps:
            bg += r_gps
            bv += r_gv
        if abs(phi) <= fcap:
            bf += r_flow
        if ctx.near_landmark(x, y, lrange):
            bl += r_lmk
        if bt >= blk_T - 1e-9 or bturn >= tcap - 1e-12:
            blocks.append((bt, math.atan2(bs, bc), bg, bv, bf, bl, x, y))
            bt = bc = bs = bg = bv = bf = bl = bturn = 0.0
    if bt > 1e-9:
        blocks.append((bt, math.atan2(bs, bc), bg, bv, bf, bl, x, y))
    p.blocks = np.array(blocks) if blocks else np.zeros((0, 8))
    p.duration = t
    p.fuel_used = fuel - st.fuel
    p.end = PlanState(x, y, psi, phi, fuel, st.t + t)
    p.sweep = (prim.sweep_cell, prim.d) if kind == SWEEP else None
    p.xs, p.ys = xs, ys
    return p


# ------------------------------------------------------------ C fast path
_LIB = None


def _lib():
    """Compile mission/_path.c once (gcc -O3) and load it; None if no
    compiler is available, in which case plan_path (Python) is used."""
    global _LIB
    if _LIB is not None:
        return _LIB or None
    import ctypes
    import os
    import subprocess
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, "_path.c")
    out_dir = os.path.join(here, "_build")
    so = os.path.join(out_dir, "_path.so")
    try:
        if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(src):
            os.makedirs(out_dir, exist_ok=True)
            tmp = so + f".{os.getpid()}.tmp"
            subprocess.run([os.environ.get("CC") or "gcc", "-O3", "-march=native", "-shared", "-fPIC"]
                           + (["-static-libgcc"] if os.name == "nt" else []) + ["-o", tmp,
                            src, "-lm"], check=True, capture_output=True)
            os.replace(tmp, so)
        lib = ctypes.CDLL(so)
    except (OSError, subprocess.CalledProcessError):
        _LIB = False
        return None
    P = ctypes.POINTER(ctypes.c_double)
    PI = ctypes.POINTER(ctypes.c_int)
    lib.plan_path.argtypes = [ctypes.c_int, P, P, P, P, P, PI, P, ctypes.c_int, P,
                              ctypes.c_int, P, ctypes.c_int, P, ctypes.c_int, P, PI]
    lib.plan_path.restype = ctypes.c_int
    _LIB = lib
    return lib


def _ctx_arrays(ctx):
    if getattr(ctx, "_carr", None) is None:
        jam = np.concatenate([v.ravel() for v in ctx.jammed]) if ctx.jammed else np.zeros(2)
        jn = np.array([len(v) for v in ctx.jammed] or [0], dtype=np.int32)
        bb = np.array([b[:4] for b in ctx._jam] or [[0, 0, 0, 0]], float).ravel()
        lm = np.ascontiguousarray(ctx.landmark_arr.ravel() if len(ctx.landmark_arr)
                                  else np.zeros(2))
        ctx._carr = (np.ascontiguousarray(jam, float), jn, bb, lm)
    return ctx._carr


def plan_path_fast(kind, st, ctx, wind, V_hat, b_hat, g3, mass0):
    """plan_path with the loop in C (mission/_path.c). Same result as
    plan_path, to rounding (tested)."""
    lib = _lib()
    if lib is None:
        return plan_path(kind, st, ctx, wind, V_hat, b_hat, g3.fuel_flow, mass0)
    import ctypes
    cfg = ctx.cfg
    m, s = cfg.mission, cfg.sensors
    prim = Primitive(kind, ctx, st.x, st.y, st.psi)
    p = Path()
    p.kind, p.feasible = kind, prim.feasible
    if not prim.feasible:
        return p
    dt = m.path_dt
    prm = np.array([dt, cfg.limits.tau_phi, wind[0], wind[1], V_hat, b_hat,
                    m.covariance_step, dt * s.gps_rate, dt / cfg.nav.gps_vel_interval,
                    dt / s.flow_interval * (1.0 - ctx.flow_dropout), dt / s.landmark_interval,
                    s.landmark_range, s.flow_max_bank, m.primitive_timeout, m.arrive_radius,
                    m.goto_bank, m.orbit_bank, G0, g3.rho, g3.S, g3.cdp, g3.k_ind, g3.p_avail,
                    cfg.propulsion.eta_prop, cfg.propulsion.bsfc, mass0,
                    m.covariance_max_turn, run_out(cfg, kind), goto_radius(cfg)], float)
    stv = np.array([st.x, st.y, st.psi, st.phi, st.fuel], float)
    tgt = np.array(prim.target if prim.target is not None else (0.0, 0.0), float)
    lanes = np.array(prim.lanes if kind == SWEEP else [(0, 0, 0)] * 3, float).ravel()
    jam, jn, bb, lm = _ctx_arrays(ctx)
    max_steps = int(m.primitive_timeout / dt) + 2
    max_blocks = max_steps + 2
    blocks = np.zeros((max_blocks, 8))
    xy = np.zeros((max_steps + 1, 2))
    end = np.zeros(6)
    nsteps = ctypes.c_int(0)
    D = lambda a: a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))
    nb = lib.plan_path(kind, D(prm), D(stv), D(tgt), D(lanes), D(jam),
                       jn.ctypes.data_as(ctypes.POINTER(ctypes.c_int)), D(bb),
                       len(ctx.jammed), D(lm), len(ctx.landmarks), D(blocks), max_blocks,
                       D(xy), max_steps, D(end), ctypes.byref(nsteps))
    if nb < 0:
        return plan_path(kind, st, ctx, wind, V_hat, b_hat, g3.fuel_flow, mass0)
    p.blocks = blocks[:nb].copy()
    p.duration = end[5]
    p.fuel_used = end[4] - st.fuel
    p.end = PlanState(end[0], end[1], end[2], end[3], end[4], st.t + end[5])
    p.sweep = (prim.sweep_cell, prim.d) if kind == SWEEP else None
    n = nsteps.value
    p.xs, p.ys = list(xy[:n + 1, 0]), list(xy[:n + 1, 1])
    return p
