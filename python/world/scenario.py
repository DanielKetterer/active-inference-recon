"""N1: seeded scenario generator and named fixtures.

A Scenario holds the truth: zones, landmarks, targets, wind, the hidden
sensor errors (b, k), the base, and the fuel budget. Agents receive only
what the spec marks as known (map, zones, landmarks, intel prior, base,
budget); `Scenario.known()` returns exactly that.
"""

from dataclasses import dataclass, field
import math

import numpy as np

from config import Config, derived
from world.zones import JammedZone, ThreatZone, Landmark, Zones


@dataclass
class Scenario:
    name: str
    seed: int
    area: float
    cell: float
    base: np.ndarray
    zones: Zones
    intel_prior: np.ndarray          # (cells, cells), indexed [row, col]
    targets: list                    # list of (col, row)
    target_positions: np.ndarray     # (n, 2) metres
    wind_steady: np.ndarray
    turbulence: str
    heading_bias: float              # hidden b
    airspeed_scale: float            # hidden k
    fuel_budget: float
    intruders: list = field(default_factory=list)   # N8
    flow_dropout: float = None       # None: config default. Known terrain (sec. 11 t)

    def known(self):
        """What the agent is allowed to know at the start."""
        return {"area": self.area, "cell": self.cell, "base": self.base.copy(),
                "jammed": [z.vertices.copy() for z in self.zones.jammed],
                "threats": [(z.center.copy(), z.radius) for z in self.zones.threats],
                "landmarks": [lm.position.copy() for lm in self.zones.landmarks],
                "intel_prior": self.intel_prior.copy(),
                "fuel_budget": self.fuel_budget,
                "flow_dropout": self.flow_dropout}

    def cell_of(self, x, y):
        n = int(round(self.area / self.cell))
        c = min(n - 1, max(0, int(x // self.cell)))
        r = min(n - 1, max(0, int(y // self.cell)))
        return c, r

    def cell_center(self, c, r):
        return np.array([(c + 0.5) * self.cell, (r + 0.5) * self.cell])


def fuel_budget(cfg):
    """On-station time sized to search coverage_fraction of the area in calm
    air, plus transit, at cruise fuel flow, plus the reserve."""
    sc = cfg.scenario
    n_cells = sc.cells ** 2
    on_station = sc.coverage_fraction * n_cells * sc.cell_sweep_time
    transit = sc.transit_allowance * math.sqrt(2) * sc.area / cfg.airframe.v_cruise
    ff = derived(cfg)["fuel_flow_cruise"][0]
    return (on_station + transit) * ff * (1 + cfg.mission.fuel_reserve)


def _polygon(rng, center, across):
    n = int(rng.integers(6, 9))
    ang = np.sort(rng.uniform(0, 2 * np.pi, n) + np.linspace(0, 2 * np.pi, n, endpoint=False)) % (2 * np.pi)
    ang = np.sort(ang)
    r = across / 2 * rng.uniform(0.85, 1.0, n)
    return np.column_stack([center[0] + r * np.cos(ang), center[1] + r * np.sin(ang)])


def _edge_cell(rng, n):
    side = int(rng.integers(4))
    i = int(rng.integers(n))
    return [(i, 0), (n - 1, i), (i, n - 1), (0, i)][side]


def _intel_prior(rng, n, n_targets):
    """Smooth intel weights (a floor plus a few bumps). Targets are drawn from
    these weights, and the prior is the matching marginal, so the prior is
    honest about where targets are."""
    yy, xx = np.mgrid[0:n, 0:n] + 0.5
    w = np.full((n, n), 0.2)
    for _ in range(int(rng.integers(2, 5))):
        cx, cy = rng.uniform(0, n, 2)
        s = rng.uniform(1.5, 4.0)
        w += rng.uniform(0.5, 2.0) * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * s * s))
    w /= w.sum()
    idx = rng.choice(n * n, size=n_targets, replace=False, p=w.ravel())
    prior = np.clip(n_targets * w, 1e-4, 0.95)
    targets = [(int(k % n), int(k // n)) for k in idx]
    return prior, targets


def generate(seed, cfg=None, name=None):
    cfg = cfg or Config()
    sc, se = cfg.scenario, cfg.sensors
    rng = np.random.default_rng(seed)
    n, A = sc.cells, sc.area
    cell = A / n
    bc = _edge_cell(rng, n)
    base = np.array([(bc[0] + 0.5) * cell, (bc[1] + 0.5) * cell])

    jammed = []
    for _ in range(int(rng.integers(sc.jammed_zones[0], sc.jammed_zones[1] + 1))):
        for _attempt in range(200):
            across = rng.uniform(*sc.jammed_size)
            c = rng.uniform(across / 2, A - across / 2, 2)
            poly = JammedZone(_polygon(rng, c, across))
            far_from_base = np.linalg.norm(c - base) > across / 2 + 2 * cell
            apart = all(np.linalg.norm(c - z.centroid) > (across + z.across) / 2
                        for z in jammed)
            if far_from_base and apart and not poly.contains(*base):
                jammed.append(poly)
                break
    threats = []
    for _ in range(int(rng.integers(sc.threat_zones[0], sc.threat_zones[1] + 1))):
        for _attempt in range(200):
            z = jammed[int(rng.integers(len(jammed)))]
            r = rng.uniform(*sc.threat_radius)
            ang = rng.uniform(0, 2 * np.pi)
            d = rng.uniform(0, z.across / 2 + r / 2)     # inside or beside
            c = z.centroid + d * np.array([np.cos(ang), np.sin(ang)])
            if np.linalg.norm(c - base) > r + 2 * cell and np.all((c > 0) & (c < A)):
                threats.append(ThreatZone(c, r))
                break
    landmarks = []
    n_lm = int(rng.integers(sc.landmarks[0], sc.landmarks[1] + 1))
    while len(landmarks) < 2:                             # at least 2 inside jammed zones
        p = rng.uniform(0, A, 2)
        if any(z.contains(*p) for z in jammed):
            landmarks.append(Landmark(p, f"L{len(landmarks) + 1}"))
    while len(landmarks) < n_lm:
        landmarks.append(Landmark(rng.uniform(0, A, 2), f"L{len(landmarks) + 1}"))

    n_t = int(rng.integers(sc.targets[0], sc.targets[1] + 1))
    prior, targets = _intel_prior(rng, n, n_t)
    tpos = np.array([[(c + rng.uniform(0.1, 0.9)) * cell, (r + rng.uniform(0.1, 0.9)) * cell]
                     for c, r in targets])
    ws = rng.uniform(*sc.wind_speed)
    wd = rng.uniform(0, 2 * np.pi)
    return Scenario(name=name or f"seed-{seed}", seed=seed, area=A, cell=cell, base=base,
                    zones=Zones(jammed, threats, landmarks), intel_prior=prior,
                    targets=targets, target_positions=tpos,
                    wind_steady=ws * np.array([np.cos(wd), np.sin(wd)]),
                    turbulence=sc.turbulence,
                    heading_bias=rng.uniform(-se.heading_bias_max, se.heading_bias_max),
                    airspeed_scale=rng.uniform(-se.airspeed_scale_max, se.airspeed_scale_max),
                    fuel_budget=fuel_budget(cfg))


# ------------------------------------------------------------------ fixtures
def _square(cx, cy, half):
    return np.array([[cx - half, cy - half], [cx + half, cy - half],
                     [cx + half, cy + half], [cx - half, cy + half]])


def _fixture(name, jammed, threats, landmarks, hot_cells, wind, b_deg, k, cfg):
    n, A = cfg.scenario.cells, cfg.scenario.area
    cell = A / n
    prior = np.full((n, n), 0.01)
    for c, r in hot_cells:
        prior[r, c] = 0.5
    targets = list(hot_cells[: max(1, len(hot_cells) // 2)])
    tpos = np.array([[(c + 0.5) * cell, (r + 0.5) * cell] for c, r in targets])
    base = np.array([(n // 2 + 0.5) * cell, 0.5 * cell])          # south edge, middle
    return Scenario(name=name, seed=-1, area=A, cell=cell, base=base,
                    zones=Zones([JammedZone(v) for v in jammed],
                                [ThreatZone(np.array(c), r) for c, r in threats],
                                [Landmark(np.array(p), f"L{i + 1}") for i, p in enumerate(landmarks)]),
                    intel_prior=prior, targets=targets, target_positions=tpos,
                    wind_steady=np.array(wind, dtype=float), turbulence="light",
                    heading_bias=b_deg * math.pi / 180, airspeed_scale=k,
                    fuel_budget=fuel_budget(cfg))


def fixture(name, cfg=None):
    """Named, hand-built scenarios, one per scene (spec, Visualization).
    Scenes 5 and 6 (traffic, inferred dodge) arrive with N8 and N9.

    A `_noflow` suffix gives the same scenario with optical-flow dropout
    0.5 (model sec. 11 t, added before any N4 run)."""
    cfg = cfg or Config()
    if name.endswith("_noflow"):
        sc = fixture(name[: -len("_noflow")], cfg)
        sc.name, sc.flow_dropout = name, 0.5
        return sc
    if name == "calibrate_edge":
        # a jammed zone sits between the base and the high-prior cells; a
        # crosswind makes heading bias and wind matter for the entry
        return _fixture(name, [_square(30000, 32000, 10000)],
                        [((42000, 30000), 5000)], [(26000, 36000), (34000, 28000), (8000, 10000)],
                        [(9, 13), (10, 14), (11, 13)], wind=(14.0, 4.0), b_deg=2.5, k=0.03, cfg=cfg)
    if name == "landmark_detour":
        # a threat zone inside the jammed zone, with a landmark off to one side
        return _fixture(name, [_square(30000, 34000, 11000)],
                        [((30000, 34000), 5000)], [(21000, 30000), (38000, 41000), (50000, 8000)],
                        [(10, 14), (8, 13), (11, 16)], wind=(-6.0, 9.0), b_deg=-2.0, k=-0.02, cfg=cfg)
    if name == "reacquire_gps":
        # a large zone with targets deep inside: search blurs without fixes
        return _fixture(name, [_square(30000, 36000, 12500)],
                        [((47000, 36000), 4000)], [(24000, 44000), (36000, 28000), (10000, 50000)],
                        [(9, 12), (10, 13), (11, 12), (9, 14)], wind=(9.0, -3.0), b_deg=3.0, k=0.04, cfg=cfg)
    if name == "headwind_fuel":
        # strong wind blowing away from base: the return leg is a headwind
        return _fixture(name, [_square(30000, 40000, 9000)],
                        [((18000, 40000), 5000), ((42000, 40000), 5000)],
                        [(27000, 44000), (34000, 36000), (12000, 20000)],
                        [(9, 15), (10, 16), (11, 15)], wind=(0.0, 20.0), b_deg=1.5, k=-0.03, cfg=cfg)
    if name in ("threat_drift", "threat_drift_mirror"):
        # N5 (sec. 11 ae): launch from a GPS-denied field. The jammed zone
        # covers the base and the whole route north to the hot cells (y 0.5
        # to 37.5 km). Flow is available but cannot see heading bias (sec.
        # 4.3), so the true track rotates by -b about the base: with b = +3
        # deg it drifts east, about 1.6 km by y = 33 km. The threat's edge
        # clears the believed straight route north by 700 m, on the east. A
        # landmark 2.5 km west of the route at y = 12 km gives a fix; a fix
        # across a turn calibrates b. The mirror (b = -3 deg) drifts west,
        # away from the threat: the control.
        b = 3.0 if name == "threat_drift" else -3.0
        x0 = (cfg.scenario.cells // 2 + 0.5) * (cfg.scenario.area / cfg.scenario.cells)
        r = 7000.0
        return _fixture(name, [_square(x0, 19000, 18500)],
                        [((x0 + 700.0 + r, 33000.0), r)],
                        [(x0 - 2500.0, 12000.0), (x0 - 12000.0, 30000.0), (50000.0, 50000.0)],
                        [(10, 15), (10, 16), (11, 16)], wind=(0.0, 6.0), b_deg=b, k=0.02,
                        cfg=cfg)
    if name == "headwind_fuel_graded":
        # N5 (sec. 11 af): headwind_fuel with a graded prior, so the fuel
        # shadow price can move (the 2-valued fixture prior holds it flat).
        # Value rises downwind (north), so the return leg is a headwind.
        sc = fixture("headwind_fuel", cfg)
        n = cfg.scenario.cells
        rr, cc = np.mgrid[0:n, 0:n]
        prior = 0.01 + 0.15 * (rr / (n - 1)) ** 1.5 * np.exp(-((cc - n / 2 + 0.5) / 6.0) ** 2)
        for c, r_ in [(9, 15), (10, 16), (11, 15)]:
            prior[r_, c] = 0.5
        sc.name, sc.intel_prior = name, prior
        return sc
    if name.startswith("denied_launch_"):
        # N5, H5.6 (scene 1 reinstated as a new hypothesis, Dec 18 2026): the
        # base sits inside a jammed zone whose southern (GPS) edge is d km
        # away; the hot cells lie north, beyond the zone. No threat and no
        # landmark near the route, so calibration has one source: GPS
        # outside the zone, a detour of about 2d km.
        d_km = float(name[len("denied_launch_"):])
        cell = cfg.scenario.area / cfg.scenario.cells
        x0, y0 = (cfg.scenario.cells // 2 + 0.5) * cell, 4.5 * cell
        south = y0 - 1000.0 * d_km
        north = y0 + 24000.0
        jam = np.array([[x0 - 12000, south], [x0 + 12000, south],
                        [x0 + 12000, north], [x0 - 12000, north]])
        sc = _fixture(name, [jam], [], [(5000.0, 55000.0), (55000.0, 55000.0), (5000.0, 5000.0)],
                      [(10, 16), (10, 17), (11, 17)], wind=(4.0, 3.0), b_deg=2.5, k=0.02,
                      cfg=cfg)
        sc.base = np.array([x0, y0])
        return sc
    raise KeyError(f"unknown fixture {name!r} (scenes 5 and 6 come with N8, N9)")


DENIED_LAUNCH = ("denied_launch_1", "denied_launch_3", "denied_launch_5", "denied_launch_8")
FIXTURES = ("calibrate_edge", "landmark_detour", "reacquire_gps", "headwind_fuel")
N5_FIXTURES = ("threat_drift", "threat_drift_mirror", "headwind_fuel_graded")   # sec. 11 ae, af
VARIANTS = ("calibrate_edge_noflow", "landmark_detour_noflow")      # sec. 11 t


# ------------------------------------------------- N5 sweep family (ruling ak)
def fuel_budget_minutes(cfg, minutes):
    """Budget for a mission of about `minutes` at cruise, plus the reserve."""
    ff = derived(cfg)["fuel_flow_cruise"][0]
    return minutes * 60.0 * ff * (1 + cfg.mission.fuel_reserve)


def generate_crossing(seed, cfg=None, across=None, wind_speed=None, flow_dropout=None,
                      name=None, layout=None):
    """Ruling ak: one jammed zone lies between the base and the high-prior
    region, so a useful mission crosses denied airspace or flies around it.
    Everything else is drawn per seed as in generate(). across, wind_speed
    and flow_dropout are the swept quantities (None: drawn or default)."""
    cfg = cfg or Config()
    sc, se, sw = cfg.scenario, cfg.sensors, cfg.sweep
    layout = layout or sw.crossing_layout
    rng = np.random.default_rng(seed)
    n, A = sc.cells, sc.area
    cell = A / n
    side = int(rng.integers(4))
    i = int(rng.integers(2, n - 2))                       # keep off the corners
    bc = [(i, 0), (n - 1, i), (i, n - 1), (0, i)][side]
    u = np.array([(0.0, 1.0), (-1.0, 0.0), (0.0, -1.0), (1.0, 0.0)][side])   # inward
    v = np.array([-u[1], u[0]])                                              # sideways
    base = np.array([(bc[0] + 0.5) * cell, (bc[1] + 0.5) * cell])

    if across is None:
        across = rng.uniform(*sc.jammed_size)
    lateral = rng.uniform(-sw.crossing_lateral, sw.crossing_lateral)
    c = base + u * (sw.crossing_gap + across / 2) + v * lateral
    c = np.clip(c, across / 2, A - across / 2)
    zone = JammedZone(_polygon(rng, c, across))

    threats = []
    for _ in range(int(rng.integers(sc.threat_zones[0], sc.threat_zones[1] + 1))):
        for _attempt in range(200):
            r = rng.uniform(*sc.threat_radius)
            ang = rng.uniform(0, 2 * np.pi)
            if layout == "inside":                          # on or beyond the edge
                d = rng.uniform(across / 2, across / 2 + r / 2)
            else:                                           # inside or beside
                d = rng.uniform(0, across / 2 + r / 2)
            tc = zone.centroid + d * np.array([np.cos(ang), np.sin(ang)])
            if np.linalg.norm(tc - base) > r + 2 * cell and np.all((tc > 0) & (tc < A)):
                threats.append(ThreatZone(tc, r))
                break
    landmarks = []
    n_lm = int(rng.integers(sc.landmarks[0], sc.landmarks[1] + 1))
    while len(landmarks) < 2:                             # at least 2 inside the zone
        p = rng.uniform(0, A, 2)
        if zone.contains(*p):
            landmarks.append(Landmark(p, f"L{len(landmarks) + 1}"))
    while len(landmarks) < n_lm:
        landmarks.append(Landmark(rng.uniform(0, A, 2), f"L{len(landmarks) + 1}"))

    # Intel: the generator's floor plus bumps. Layout 'inside': within the
    # zone, crossing_margin from its edge. Layout 'behind': from the zone
    # centre to crossing_beyond past its far side, within the zone's width.
    yy, xx = np.mgrid[0:n, 0:n] + 0.5
    w = np.full((n, n), sw.crossing_floor if layout == "inside" else 0.2)
    if layout == "inside":
        half = max(across / 2 - sw.crossing_margin, 0.0)
        near, far = sw.crossing_gap + across / 2 - half, sw.crossing_gap + across / 2 + half
        width = half
    else:
        near, far = sw.crossing_gap + across / 2, sw.crossing_gap + across + sw.crossing_beyond
        width = across / 2
    for _ in range(int(rng.integers(2, 5))):
        bump = base + u * rng.uniform(near, far) + v * (lateral + rng.uniform(-width, width))
        bx, by = np.clip(bump, cell, A - cell) / cell
        s_ = rng.uniform(*sw.crossing_bump_sigma) if layout == "inside" else rng.uniform(1.5, 4.0)
        w += rng.uniform(0.5, 2.0) * np.exp(-((xx - bx) ** 2 + (yy - by) ** 2) / (2 * s_ * s_))
    w /= w.sum()
    n_t = int(rng.integers(sc.targets[0], sc.targets[1] + 1))
    idx = rng.choice(n * n, size=n_t, replace=False, p=w.ravel())
    prior = np.clip(n_t * w, 1e-4, 0.95)
    targets = [(int(k % n), int(k // n)) for k in idx]
    tpos = np.array([[(c_ + rng.uniform(0.1, 0.9)) * cell, (r_ + rng.uniform(0.1, 0.9)) * cell]
                     for c_, r_ in targets])

    ws = rng.uniform(*sc.wind_speed) if wind_speed is None else float(wind_speed)
    wd = rng.uniform(0, 2 * np.pi)
    out = Scenario(name=name or f"crossing-{seed}", seed=seed, area=A, cell=cell, base=base,
                   zones=Zones([zone], threats, landmarks), intel_prior=prior,
                   targets=targets, target_positions=tpos,
                   wind_steady=ws * np.array([np.cos(wd), np.sin(wd)]),
                   turbulence=sc.turbulence,
                   heading_bias=rng.uniform(-se.heading_bias_max, se.heading_bias_max),
                   airspeed_scale=rng.uniform(-se.airspeed_scale_max, se.airspeed_scale_max),
                   fuel_budget=fuel_budget_minutes(cfg, sw.mission_minutes))
    out.flow_dropout = flow_dropout
    return out
