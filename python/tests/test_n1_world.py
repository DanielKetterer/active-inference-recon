"""N1 acceptance: zones, scenarios, fixtures; GPS availability."""

import math

import numpy as np
import pytest

from config import Config
from world.scenario import generate, fixture, FIXTURES, fuel_budget
from world.zones import point_in_polygon


def test_point_in_polygon_on_a_known_shape():
    sq = np.array([[0, 0], [10, 0], [10, 10], [0, 10]], float)
    assert point_in_polygon(5, 5, sq) and not point_in_polygon(15, 5, sq)
    concave = np.array([[0, 0], [10, 0], [10, 10], [5, 3], [0, 10]], float)
    assert not point_in_polygon(5, 8, concave) and point_in_polygon(5, 1, concave)


@pytest.mark.parametrize("seed", range(20))
def test_generated_scenarios_respect_the_spec_table(seed):
    cfg = Config()
    sc = generate(seed, cfg)
    s = cfg.scenario
    assert s.jammed_zones[0] <= len(sc.zones.jammed) <= s.jammed_zones[1]
    for z in sc.zones.jammed:
        assert 0.8 * s.jammed_size[0] <= z.across <= s.jammed_size[1] * 1.01
    assert s.threat_zones[0] <= len(sc.zones.threats) <= s.threat_zones[1]
    for t in sc.zones.threats:
        assert s.threat_radius[0] <= t.radius <= s.threat_radius[1]
    inside = sum(any(z.contains(*lm.position) for z in sc.zones.jammed)
                 for lm in sc.zones.landmarks)
    assert inside >= 2 and s.landmarks[0] <= len(sc.zones.landmarks) <= s.landmarks[1]
    assert s.targets[0] <= len(sc.targets) <= s.targets[1]
    assert sc.zones.gps_available(*sc.base) and not sc.zones.in_threat(*sc.base)
    assert abs(sc.heading_bias) <= cfg.sensors.heading_bias_max
    assert abs(sc.airspeed_scale) <= cfg.sensors.airspeed_scale_max
    assert 0.0 <= np.linalg.norm(sc.wind_steady) <= s.wind_speed[1]


def test_same_seed_same_scenario_and_different_seeds_differ():
    a, b, c = generate(5), generate(5), generate(6)
    assert np.allclose(a.base, b.base) and a.targets == b.targets
    assert np.allclose(a.wind_steady, b.wind_steady)
    assert not np.allclose(a.wind_steady, c.wind_steady)


def test_gps_is_unavailable_inside_jammed_zones_and_available_outside():
    sc = generate(3)
    rng = np.random.default_rng(0)
    n_in = n_out = 0
    for p in rng.uniform(0, sc.area, (5000, 2)):
        inside = any(z.contains(*p) for z in sc.zones.jammed)
        assert sc.zones.gps_available(*p) == (not inside)
        n_in += inside
        n_out += not inside
    assert n_in > 100 and n_out > 100


def test_targets_sit_in_their_cells_and_the_prior_is_known():
    sc = generate(9)
    for (c, r), p in zip(sc.targets, sc.target_positions):
        assert sc.cell_of(*p) == (c, r)
    k = sc.known()
    assert "targets" not in k and "heading_bias" not in k and "wind_steady" not in k
    assert k["intel_prior"].shape == (20, 20)


@pytest.mark.parametrize("name", FIXTURES)
def test_fixtures_build_and_keep_the_base_clear(name):
    sc = fixture(name)
    assert sc.zones.gps_available(*sc.base) and not sc.zones.in_threat(*sc.base)
    assert len(sc.zones.jammed) >= 1


def test_fuel_budget_is_sized_to_the_coverage_fraction():
    cfg = Config()
    b25 = fuel_budget(cfg)
    cfg.scenario.coverage_fraction = 0.5
    assert fuel_budget(cfg) > 1.5 * b25
    assert b25 < cfg.airframe.fuel_capacity
