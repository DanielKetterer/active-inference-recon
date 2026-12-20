"""Deliberately built scenarios for pilot checks (not part of the sweep).

Each builder takes (seed, cfg) and returns a Scenario. The geometry is fixed;
the seed only drives sensor noise, turbulence and sampled decisions. Fly one
with the compare tool:

    python -m experiments.n5_compare custom:hard_corner 0
"""

import numpy as np

from config import Config
from world.scenario import Scenario, fuel_budget_minutes
from world.zones import JammedZone, Landmark, ThreatZone, Zones

KM = 1000.0


def _prior(n, cell, bumps, floor, n_targets):
    """The crossing family's intel form: a floor plus Gaussian bumps, scaled
    to the expected target count. bumps: [(x_km, y_km, sigma_cells, amp)]."""
    yy, xx = np.mgrid[0:n, 0:n] + 0.5
    w = np.full((n, n), floor)
    for bx, by, s, a in bumps:
        w += a * np.exp(-((xx - bx * KM / cell) ** 2 + (yy - by * KM / cell) ** 2) / (2 * s * s))
    w /= w.sum()
    return np.clip(n_targets * w, 1e-4, 0.95)


def hard_corner(seed, cfg=None):
    """Every H5.9 stress at once, on purpose:
    - a 25 km jammed zone whose near edge is 4.5 km from base, with the
      intel 15 to 20 km inside it;
    - a threat whose edge is 1 km from the main intel bump, so drift while
      searching in the zone risks intrusion (CE against goal-only, H5.9b);
    - a landmark inside the zone near the bump (recalibration is possible);
    - 25 m/s wind blowing away from base: a tailwind in, a headwind home (H5.9a);
    - 50% flow dropout, heading bias and airspeed scale error at their maximum.
    Three targets sit under the bump, two elsewhere."""
    cfg = cfg or Config()
    sc, se, sw = cfg.scenario, cfg.sensors, cfg.sweep
    n, A = sc.cells, sc.area
    cell = A / n
    base = np.array([30.0 * KM, 1.5 * KM])
    zone = JammedZone(np.array([[17.5, 6.0], [42.5, 6.0], [42.5, 31.0], [17.5, 31.0]]) * KM)
    threats = [ThreatZone(np.array([36.0, 24.0]) * KM, 5.0 * KM),      # edge 1 km from the bump
               ThreatZone(np.array([21.0, 13.0]) * KM, 4.0 * KM)]
    landmarks = [Landmark(np.array([26.0, 21.0]) * KM, "L1"),           # inside, near the bump
                 Landmark(np.array([39.0, 9.0]) * KM, "L2"),            # inside, near the entry
                 Landmark(np.array([8.0, 40.0]) * KM, "L3")]
    tpos = np.array([[29.4, 23.6], [30.8, 25.9], [27.9, 25.2],          # under the bump
                     [12.0, 45.0], [50.0, 15.0]]) * KM
    targets = [(int(x // cell), int(y // cell)) for x, y in tpos]
    prior = _prior(n, cell, [(30.0, 24.0, 1.5, 2.0), (27.5, 27.0, 1.2, 1.0)],
                   sw.crossing_floor, len(tpos))
    out = Scenario(name="hard_corner", seed=seed, area=A, cell=cell, base=base,
                   zones=Zones([zone], threats, landmarks), intel_prior=prior,
                   targets=targets, target_positions=tpos,
                   wind_steady=np.array([0.0, 25.0]),                    # blowing away from base
                   turbulence=sc.turbulence,
                   heading_bias=se.heading_bias_max,
                   airspeed_scale=se.airspeed_scale_max,
                   fuel_budget=fuel_budget_minutes(cfg, sw.mission_minutes))
    out.flow_dropout = 0.5
    return out


SCENARIOS = {"hard_corner": hard_corner}
