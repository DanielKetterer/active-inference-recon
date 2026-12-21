"""N6: replay schema 1.0. Each test here is run against a deliberate defect
by tools/n6_mutants.py."""

import copy
import json
import math

import numpy as np
import pytest

from config import Config
from interface import replay as R
from mission.agent import MissionAgent
from sim.mission import fly_mission
from world.scenario import fixture
from world.zones import ThreatZone

SEED, T_MAX = 101, 420.0                     # not a scene's seed


def _scenario(cfg):
    """calibrate_edge without flow, launched from inside a small threat zone
    (so dwell is not trivially zero) with likely cells near the base (so the
    search map moves)."""
    sc = fixture("calibrate_edge_noflow", cfg)
    sc.zones.threats.append(ThreatZone(sc.base.copy(), 800.0))
    sc.intel_prior[:3, 8:13] = 0.3
    return sc


@pytest.fixture(scope="module")
def flown():
    cfg = Config()
    maps = []
    plan = MissionAgent.plan

    def spy(self):
        maps.append(self.smap.cell_probs())
        return plan(self)
    MissionAgent.plan = spy
    try:
        sc = _scenario(cfg)
        rec = R.Recorder(sc)
        on = fly_mission(sc, seed=SEED, cfg=cfg, max_time=T_MAX, recorder=rec)
    finally:
        MissionAgent.plan = plan
    off = fly_mission(_scenario(cfg), seed=SEED, cfg=cfg, max_time=T_MAX)
    run = rec.run(on, SEED, "sample", {"note": "test"})
    return {"on": on, "off": off, "run": run, "maps": maps,
            "doc": {"schema": R.SCHEMA, "scene": {"id": "test"}, "runs": {"full": run}}}


@pytest.fixture(scope="module")
def back(flown):
    return R.loads(R.dumps(flown["doc"]))["runs"]["full"]


def test_recording_does_not_change_the_mission(flown):
    a, b = flown["on"], flown["off"]
    assert a["threat_dwell"] > 0 and len(a["decisions"]) >= 2 and len(a["looks"]) > 10
    for k in ("t", "x", "y", "psi", "m", "P", "fuel", "wind_hat"):
        np.testing.assert_array_equal(a[k], b[k], err_msg=k)
    assert a["fuel_end"] == b["fuel_end"] and a["threat_dwell"] == b["threat_dwell"]
    np.testing.assert_array_equal(a["search_map"].Q, b["search_map"].Q)
    assert len(a["decisions"]) == len(b["decisions"])
    for p, q in zip(a["decisions"], b["decisions"]):
        assert (p["t"], p["action"], tuple(p["plan"])) == (q["t"], q["action"], tuple(q["plan"]))
        np.testing.assert_array_equal(p["G"], q["G"])


def test_round_trip_within_half_a_unit_and_then_exact(flown, back):
    src = R._columnar(flown["run"])
    for s, cols in R._columnar(back).items():
        for name, q in R.COLUMNS[s].items():
            if q == 0:
                assert cols[name] == [bool(v) for v in src[s][name]], (s, name)
            else:
                np.testing.assert_allclose(cols[name], np.asarray(src[s][name], float),
                                           rtol=0, atol=0.5 / q + 1e-9, err_msg=f"{s}.{name}")
    text = R.dumps({"schema": R.SCHEMA, "scene": {}, "runs": {"full": back}})
    assert R.loads(text)["runs"]["full"] == back
    # records, not columns, pass through unchanged
    assert back["mission"]["decisions"] == flown["run"]["mission"]["decisions"]


@pytest.mark.parametrize("values,q,kind", [
    ([5.0] * 50, 10, "const"), (np.arange(500) * 0.5 + 1000, 100, "diff"),
    ([3.0, -900.0, 4.0, 812.0], 1, "v"), ([True, True, False, True], 0, "flips"), ([], 10, "v")])
def test_each_column_encoding(values, q, kind):
    col = json.loads(json.dumps(R.encode(values, q)))
    assert kind in col
    np.testing.assert_allclose(R.decode(col), values, atol=0.5 / max(q, 1))


def test_streams_run_at_their_own_rates(flown, back):
    on = flown["on"]
    t = np.array(back["truth"]["t"])
    np.testing.assert_allclose(np.diff(t[:-1]), 1.0 / R.TRUTH_HZ, atol=0.011)
    assert 0 < t[-1] - t[-2] <= 0.51 and abs(t[-1] - on["t_end"]) < 0.11
    np.testing.assert_allclose(np.diff(back["mission"]["belief"]["t"]), 1.0, atol=0.11)
    assert [d["t"] for d in back["mission"]["decisions"]] == \
        [round(d["t"], 2) for d in on["decisions"]]
    assert len(back["mission"]["looks"]) == len(on["looks"])
    fe = back["free_energy"]
    assert len(fe["t"]) == len(on["agent"].ekf.log) + len(on["looks"])      # every update
    assert set(fe["kind"]) >= {0, 1, 2, 4}


def test_truth_stream_matches_the_simulator(flown, back):
    on, tr = flown["on"], back["truth"]
    for t, x, y, fuel in list(zip(on["t"], on["x"], on["y"], on["fuel"]))[5::60]:
        i = R.at(tr["t"], t)
        assert abs(tr["t"][i] - t) < 0.011
        assert math.hypot(tr["x"][i] - x, tr["y"][i] - y) < 0.1
        assert abs(on["scenario"].fuel_budget - fuel - tr["fuel_left"][i]) < 0.006
    assert tr["dwell"][-1] == pytest.approx(on["threat_dwell"], abs=0.11)


def test_free_energy_equals_surprise(back):
    fe = back["free_energy"]
    np.testing.assert_allclose(fe["F"], fe["surprise"], atol=0.0011)        # exact updates
    np.testing.assert_allclose(np.subtract(fe["complexity"], fe["accuracy"]), fe["F"], atol=0.0016)


def test_sparse_map_reproduces_the_agents_map(flown, back):
    for d, dense in zip(back["mission"]["decisions"], flown["maps"]):
        np.testing.assert_allclose(R.map_after(back, d["n_looks"]), dense, atol=5.1e-5)
    last = R.map_after(back, len(back["mission"]["looks"]))
    np.testing.assert_allclose(last, flown["on"]["search_map"].cell_probs(), atol=5.1e-5)
    assert np.abs(last - np.array(back["meta"]["prior"])).max() > 0.01      # it moved


def test_plans_carry_every_term_and_the_terms_make_G(back):
    meta = back["meta"]
    gains, costs = meta["epistemic"] + meta["pragmatic_gain"], meta["pragmatic_cost"]
    assert sorted(gains + costs) == sorted(meta["terms"])
    for d in back["mission"]["decisions"]:
        assert len(d["top"]) == min(8, d["n_plans"])
        assert [p["G"] for p in d["top"]] == sorted(p["G"] for p in d["top"])
        assert d["chosen"]["plan"][0] == d["action"]
        assert sum(d["marginal"]) == pytest.approx(1.0, abs=1e-5)
        for p in d["top"] + [d["chosen"], *d["picks"].values()]:
            assert set(p["terms"]) == set(meta["terms"])
            g = sum(p["terms"][k] for k in costs) - sum(p["terms"][k] for k in gains)
            assert p["G"] == pytest.approx(g, abs=1e-3)


def test_baseline_picks_come_from_their_own_scoring(back):
    for d in back["mission"]["decisions"]:
        assert set(d["picks"]) == {"full", "goal_only", "ce"}
        for k in ("goal_only", "ce"):
            assert d["picks"][k]["terms"]["ig_nav"] == d["picks"][k]["terms"]["ig_search"] == 0
        full = d["picks"]["full"]
        assert full["action"] == int(np.argmax(d["marginal"]))
        assert full["p"] == max(d["marginal"])


def test_ellipse_columns_are_the_95_percent_ellipse(back):
    b = back["mission"]["belief"]
    for i in range(3, len(b["t"]), 50):
        P = np.array([[b["xx"][i], b["xy"][i]], [b["xy"][i], b["yy"][i]]])
        u = np.array([math.cos(b["tilt"][i]), math.sin(b["tilt"][i])])
        v = np.array([-u[1], u[0]])
        # points on the ellipse have Mahalanobis distance^2 = chi2(2, 0.95)
        for axis, r in ((u, b["major"][i]), (v, b["minor"][i])):
            assert r * r * axis @ np.linalg.solve(P, axis) == pytest.approx(5.991, rel=0.03)


def test_fast_levels_are_present_and_empty(back):
    for s, hz in (("tactical", 1.0), ("reflex", 50.0)):
        assert back[s]["built"] is False and back[s]["rate_hz"] == hz
        assert all(v == [] for v in back[s].values() if isinstance(v, list))
    assert back["mission"]["messages"] == []


def test_reader_refuses_what_it_does_not_know(flown):
    good = json.loads(R.dumps(flown["doc"]))

    def refuses(change, match):
        bad = copy.deepcopy(good)
        change(bad, bad["runs"]["full"])
        with pytest.raises(R.ReplayError, match=match):
            R.loads(json.dumps(bad))
    refuses(lambda d, r: d.update(schema="1.1"), "schema")
    refuses(lambda d, r: d.pop("schema"), "schema")
    refuses(lambda d, r: r.pop("reflex"), "reflex")
    refuses(lambda d, r: r["tactical"]["tracks"].append(1), "not built")
    refuses(lambda d, r: r["truth"].pop("x"), "columns")
    refuses(lambda d, r: r["score"].update(err={"q": 1, "v": [1]}), "length")
    refuses(lambda d, r: r["score"].update(t={"q": 1, "v": list(range(len(R.decode(
        r["score"]["t"]))))[::-1]}), "backwards")
    with pytest.raises(R.ReplayError, match="finite"):
        R.encode([1.0, float("nan")], 10)
