"""N5: the lawnmower baseline (spec: "no model")."""

import dataclasses

import numpy as np

from config import Config
from mission.guidance import RETURN, SWEEP, TRANSIT
from mission.lawnmower import LawnmowerAgent, boustrophedon
from sim.mission import fly_mission
from world.scenario import generate


def test_boustrophedon_visits_every_cell_once_outward_from_base():
    n = 20
    order = boustrophedon(n, (10, 0))
    assert len(order) == n * n and len(set(order)) == n * n
    rows = [r for _, r in order]
    assert rows == sorted(rows)                       # base row first, outward
    assert order[0][1] == 0 and order[n][1] == 1
    # consecutive cells within a row are adjacent (no wasted crossings)
    for a, b in zip(order, order[1:]):
        if a[1] == b[1]:
            assert abs(a[0] - b[0]) == 1


def test_lawnmower_sweeps_in_order_and_ignores_the_prior():
    cfg = Config()
    sc = generate(0, cfg)
    ag = LawnmowerAgent(sc.known(), cfg)
    out = fly_mission(sc, cfg=cfg, seed=0, agent=ag, max_time=40 * 60)
    acts = [d["action"] for d in out["decisions"]]
    assert set(acts) <= set(TRANSIT) | {SWEEP}
    sweeps = [d["target"] for d in out["decisions"] if d["action"] == SWEEP]
    assert len(sweeps) >= 5
    assert sweeps == ag.order[: len(sweeps)]         # strictly in the fixed order
    assert all(d["time"] == 0.0 for d in out["decisions"])


def test_lawnmower_turns_home_with_fuel_for_the_trip():
    cfg = Config()
    sc = generate(0, cfg)
    sc.fuel_budget = 0.25 * sc.fuel_budget            # a short mission
    ag = LawnmowerAgent(sc.known(), cfg)
    out = fly_mission(sc, cfg=cfg, seed=0, agent=ag, max_time=8 * 3600)
    assert out["outcome"] == "returned"
    assert out["decisions"][-1]["action"] == RETURN
    assert sc.fuel_budget - out["fuel_end"] > 0.5 * cfg.mission.fuel_reserve * sc.fuel_budget
