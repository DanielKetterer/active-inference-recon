"""Ruling cn: below the fuel reserve the mission planner must still tell plans
apart by the fuel they use. On the planner that flew N8 every plan there cost
the same 50 nats, so Return had no advantage and 35 of 200 missions ran dry
(hypotheses.md, "A planner defect the missions exposed")."""

import functools
import math

import numpy as np
import pytest

from config import Config, release1_config
from estimation.search_map import SearchMap
from experiments.n8_pilot import mission_scenario
from mission import search_terms as ST
from mission.guidance import RETURN, MapCtx
from mission.planner import MODES, G_of, Planner, select
from tests.test_n4_planner import _gps_belief

SEEDS = (28, 43, 95)                                    # maps of three missions that ran dry


def planner(seed, cfg=None):
    cfg = cfg or Config()
    known = mission_scenario(seed, cfg).known()
    ctx = MapCtx(known, cfg)
    return Planner(ctx, ST.SearchTerms(SearchMap(known["intel_prior"], known["cell"], cfg), cfg), cfg)


def scored(pl, share, km=8.0, bearing=-math.pi / 2, psi=math.pi / 2):
    """Every plan's scores at `km` from base, with fuel to fly home and `share`
    of the reserve left on landing."""
    ctx, cfg = pl.ctx, pl.cfg
    pos = np.clip(ctx.base + 1000 * km * np.array([math.cos(bearing), math.sin(bearing)]), 1000.0, 59000.0)
    m, P = _gps_belief(cfg, pos, minutes=2.0)
    ff = float(pl.g3.fuel_flow(cfg.airframe.v_cruise, 0.0, cfg.airframe.mass_mtow))
    home = math.hypot(*(ctx.base - pos)) / cfg.airframe.v_cruise * ff
    left = home + share * cfg.mission.fuel_reserve * ctx.budget
    return pl.evaluate(m, P, pos[0], pos[1], psi, 0.0, ctx.budget - left)


def fly_on(pl, share, mode="full", limit=14, **where):
    """Follow the planner's own choices along its planned path until it returns.
    The search map is never updated, so searching never loses its appeal.
    Returns the share of the reserve left on landing, or None if it never lands."""
    r, reserve = scored(pl, share, **where), pl.cfg.mission.fuel_reserve * pl.ctx.budget
    for _ in range(limit):
        a = pick(r, mode)
        n = next(s[0] for s in r["paths"] if s[0].prim == a)
        if a == RETURN or n.state.fuel >= pl.ctx.budget:
            return (pl.ctx.budget - n.state.fuel) / reserve if a == RETURN else None
        st = n.state
        r = pl.evaluate(n.m, n.P, st.x, st.y, st.psi, st.phi, st.fuel)
    return None


def pick(r, mode):
    q, marg = select(r["plans"], G_of(r["terms"], mode), 64.0)
    return int(np.argmax(marg))


@functools.lru_cache(None)
def today(seed, share):
    return scored(planner(seed), share)


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("mode, share", [("full", 0.9), ("full", 0.3), ("goal_only", 0.5), ("ce", 0.5)])
def test_below_the_reserve_every_agent_gets_home(seed, mode, share):
    """It may search on the way, but it lands, having spent little on it."""
    landed = fly_on(planner(seed), share, mode)
    assert landed is not None and landed > share - 0.2


def test_deeper_into_the_reserve_costs_more():
    """Going home is the cheapest in fuel of all plans; a plan's charge rises
    with the fuel it burns, from 50 at the line to 100 with the tank dry."""
    r = today(43, 0.9)
    c = r["terms"]["full"]["c_fuel"]
    home = r["plans"].index((RETURN,))
    assert c[home] < c.min() + 0.1 and 50.0 < c[home] < 60.0       # none saves more than 0.03 kg
    assert c.max() <= 100.0 + 1e-9 and c.max() > c[home] + 20.0
    burn = np.array([s[-1].state.fuel if not s[-1].terminal else s[-1].parent.state.fuel for s in r["paths"]])
    assert np.corrcoef(burn, c)[0, 1] > 0.8


def test_with_fuel_in_hand_nothing_changes():
    """Above the line the new charge is not there: same terms, bit for bit."""
    old = Config()
    old.mission.cost_reserve_used = 0.0
    a, b = scored(planner(43), 5.0), scored(planner(43, old), 5.0)
    assert a["plans"] == b["plans"]
    for mode in MODES:
        for k in a["terms"][mode]:
            assert np.array_equal(a["terms"][mode][k], b["terms"][mode][k]), (mode, k)


def test_the_charge_matches_a_simulation():
    """The expected share of the reserve used, against draws of the need."""
    pl = planner(43)
    reserve = pl.cfg.mission.fuel_reserve * pl.ctx.budget
    rng = np.random.default_rng(0)
    for mean, sd in ((-3.0, 2.0), (0.0, 1.0), (5.0, 3.0), (15.0, 4.0), (30.0, 2.0), (4.0, 0.0)):
        z = rng.normal(mean, sd, 400_000)
        assert pl._reserve_used(mean, sd, reserve) == pytest.approx(np.clip(z / reserve, 0, 1).mean(), abs=2e-3)


def test_recorded_runs_keep_the_planner_they_flew():
    from experiments.n8_compare import n8_config
    assert release1_config().mission.cost_reserve_used == 0.0 == n8_config().mission.cost_reserve_used
    r = scored(planner(43, n8_config()), 0.5)
    assert np.ptp(r["terms"]["full"]["c_fuel"]) < 1e-6                 # the defect itself
    assert fly_on(planner(43, n8_config()), 0.5) is None               # and what it did
