"""N4 tier-2 test (sec. 11 u): the planner's predicted calibration
information for a primitive, against what the navigation filter actually
gains when the agent flies it (turbulence, sensor noise, real rates).
Tolerance 20%, fixed in documentation/hypotheses.md before measuring."""

import numpy as np
import pytest

from config import Config
from experiments.scripted import ScriptedAgent
from mission import rollout as RO
from mission.guidance import ORBIT, LANDMARK
from sim.mission import fly_mission
from world.scenario import fixture

N = 2                                            # Transit N


def _measure(script, k0, L, seed):
    cfg = Config()
    R0 = RO.resolution(cfg)
    ld = lambda P: np.linalg.slogdet(P[2:6, 2:6] + R0)[1]
    sc = fixture("calibrate_edge", cfg)
    ag = ScriptedAgent(sc.known(), script, cfg, seed=seed)
    fly_mission(sc, seed=seed, cfg=cfg, agent=ag, max_time=3600,
                stop=lambda t, s, a: a.k > len(script))
    d0 = ag.decisions[k0]
    pred = d0["pred_prefix_ig"][L]
    actual = 0.5 * (ld(d0["P"]) - ld(ag.decisions[k0 + L]["P"]))
    return pred, actual


@pytest.mark.slow
@pytest.mark.parametrize("seed", [0, 1])
def test_orbit_with_gps_information_within_20_percent(seed):
    pred, actual = _measure([N] * 6 + [ORBIT], 6, 1, seed)
    assert pred == pytest.approx(actual, rel=0.20)


@pytest.mark.slow
@pytest.mark.xfail(strict=True, reason=(
    "Reported, not tuned (spec rule 8). The planner's prediction matches a "
    "real-rate filter on the planned path (1.78 against 1.84 nats), but the "
    "flown Landmark-then-Orbit gains only 1.30 to 1.41: the fixes depend on "
    "the true distance inside the 2 km range, and the flown orbit drifts out "
    "of it. Planning on the mean path is the approximation that misses this."))
@pytest.mark.parametrize("seed", [0, 1])
def test_landmark_then_orbit_in_zone_information_within_20_percent(seed):
    pred, actual = _measure([N] * 8 + [LANDMARK, ORBIT], 8, 2, seed)
    assert pred == pytest.approx(actual, rel=0.20)
