"""N8, ruling be: one cost table for every level (model sec. 9), and bm: the
stake is computed once, from cells charged for threats at S = 0, and that one
stake then prices every threat."""

import dataclasses
import math

import numpy as np
import pytest

from config import Config, HAZARDS, hazard_price, n8_config, release1_config
from mission.agent import MissionAgent
from mission.planner import MODES, G_of
from world.scenario import generate_crossing


def _agent(cfg, seed=1000):
    sc = generate_crossing(seed, cfg, across=20000.0, wind_speed=20.0, flow_dropout=0.2)
    return MissionAgent(sc.known(), cfg, mode="full", seed=seed)


def _evaluate(cfg, seed=1000, fuel_share=0.3, xy=(30000.0, 21000.0)):
    """One evaluation in the middle of a map whose best cells lie under a
    threat (the map of ruling am), with a position belief 80 m wide."""
    cfg = dataclasses.replace(cfg, mission=dataclasses.replace(cfg.mission, horizon=2))
    ag = _agent(cfg, seed)
    m, P = ag.ekf.m.copy(), ag.ekf.P.copy()
    m[:2] = xy
    P[:2, :2] = np.eye(2) * 80.0 ** 2
    return ag, m, P, ag.planner.evaluate(m, P, *xy, math.pi / 2, 0.0,
                                         fuel_share * ag.ctx.budget)


@pytest.fixture(scope="module")
def scaled():
    return _evaluate(Config())


@pytest.fixture(scope="module")
def flat():
    return _evaluate(release1_config())


def test_scaled_prices_equal_the_flat_ones_when_nothing_is_at_stake():
    a, b = Config(), release1_config()
    assert a.hazards.pricing == "scaled" and b.hazards.pricing == "flat"
    for h in HAZARDS:
        assert hazard_price(a, h, 0.0) == pytest.approx(hazard_price(b, h, 0.0), rel=1e-12)


def test_a_hazard_costs_its_loss_chance_times_what_it_can_destroy():
    cfg = Config()
    A = cfg.hazards.aircraft_value
    for S in (0.0, 7.8, 50.0):
        # the two hazards the ruling prices keep one ratio at every stake
        assert hazard_price(cfg, "threat_per_min", S) == pytest.approx(0.04 * (A + S))
        assert hazard_price(cfg, "loss_of_separation", S) == pytest.approx(0.6 * (A + S))
        assert hazard_price(cfg, "fuel_short", S) == A
        for h in HAZARDS:
            assert hazard_price(release1_config(), h, S) == hazard_price(release1_config(), h)


def test_unknown_hazards_switches_and_negative_stakes_are_refused():
    cfg = Config()
    with pytest.raises(ValueError):
        hazard_price(cfg, "threat")
    with pytest.raises(ValueError):
        hazard_price(cfg, "threat_per_min", -1.0)
    cfg.hazards.pricing = "Flat"
    with pytest.raises(ValueError):
        hazard_price(cfg, "threat_per_min")


def test_each_plan_pays_the_price_at_its_modes_own_stake(scaled):
    ag, _, _, r = scaled
    minutes = np.array([sum(n.threat for n in p) for p in r["paths"]]) / 60.0
    minutes_ce = np.array([sum(n.threat_ce for n in p) for p in r["paths"]]) / 60.0
    assert (minutes > 0.1).any()
    prices = {}
    for k in MODES:
        S = r["rates"][k]["stake"]
        assert S > 0.5                                    # or the test shows nothing
        prices[k] = 0.04 * (50.0 + S)
        want = prices[k] * (minutes_ce if k == "ce" else minutes)
        assert np.allclose(r["terms"][k]["c_threat"], want, rtol=1e-12)
    assert prices["full"] > prices["goal_only"]           # full also values information


def _best(v, n):
    v = np.sort(np.maximum(v, 0.0).ravel())[::-1]
    w = int(n)
    return v[:w].sum() + (n - w) * v[w]


def test_one_stake_prices_cells_and_plans_alike(scaled):
    """Independent recomputation. The stake comes from cells charged at S = 0,
    and the cells behind V_togo and the shadow price pay the price at that
    stake, as the plans inside the horizon do (ruling am's requirement)."""
    ag, m, P, r = scaled
    minutes = ag.planner._threat_share() * ag.cfg.scenario.cell_sweep_time / 60.0
    off = Config()
    off.mission.cell_value_threat = False
    free = _agent(off).planner._cell_values(P[:2, :2])
    for k in MODES:
        S, n = r["rates"][k]["stake"], r["rates"][k]["n_affordable"]
        assert _best(free[k] - 2.0 * minutes, n) == pytest.approx(S, abs=1e-9)
        want = free[k] - 0.04 * (50.0 + S) * minutes
        assert np.allclose(r["values"][k], want, rtol=0, atol=1e-9)
        assert np.abs(want - (free[k] - 2.0 * minutes)).max() > 0.1     # it moved something
        v = np.sort(np.maximum(want, 0.0).ravel())[::-1]
        assert r["rates"][k]["shadow"] == pytest.approx(
            v[math.ceil(n) - 1] / ag.cfg.scenario.cell_sweep_time, abs=1e-12)


@pytest.mark.parametrize("seed", [1000, 1003, 1007])
def test_the_one_pass_stake_is_close_to_the_self_consistent_one(seed):
    """The approximation of bm, bounded: S should solve S = best(cells priced
    at S). Solve that by bisection and compare."""
    ag, _, P, r = _evaluate(Config(), seed)
    minutes = ag.planner._threat_share() * ag.cfg.scenario.cell_sweep_time / 60.0
    base = ag.planner._cell_values(P[:2, :2])
    for k in MODES:
        S, n = r["rates"][k]["stake"], r["rates"][k]["n_affordable"]
        lo, hi = 0.0, S
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if _best(base[k] - 0.04 * mid * minutes, n) > mid else (lo, mid)
        assert 0.0 <= S - hi <= 0.02 * S


def test_flat_prices_ignore_the_stake(flat):
    _, _, _, r = flat
    minutes = np.array([sum(n.threat for n in p) for p in r["paths"]]) / 60.0
    assert r["rates"]["full"]["stake"] > 0.5
    assert np.allclose(r["terms"]["full"]["c_threat"], 2.0 * minutes, rtol=1e-12)


def test_with_no_fuel_for_a_sweep_the_two_tables_score_alike():
    # the price tables alone: both without the later charge for reserve used (cn)
    a = _evaluate(n8_config(), fuel_share=0.85)[3]
    b = _evaluate(release1_config(), fuel_share=0.85)[3]
    assert a["rates"]["full"]["stake"] == 0.0
    assert a["plans"] == b["plans"]
    for k in MODES:
        assert np.allclose(G_of(a["terms"], k), G_of(b["terms"], k), rtol=0, atol=1e-10)


def test_the_replay_reprices_exposure_at_the_mean_at_the_flying_agents_price(scaled):
    """The page's "had it trusted the mean position" pick changes the exposure
    only: the price stays the flying agent's, not CE's."""
    from interface.replay import _threat_at_mean
    ag, _, _, r = scaled
    minutes, minutes_ce = (np.array([sum(getattr(n, f) for n in p) for p in r["paths"]]) / 60.0
                           for f in ("threat", "threat_ce"))
    d = {"terms": r["terms"], "rates": r["rates"], "G": G_of(r["terms"], "full")}
    own = 0.04 * (50.0 + r["rates"]["full"]["stake"])
    want = d["G"] - own * (minutes - minutes_ce)
    assert np.abs(minutes - minutes_ce).max() > 0.01
    assert np.allclose(_threat_at_mean(d, "full", ag.cfg), want, rtol=0, atol=1e-10)
