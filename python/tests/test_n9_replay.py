"""N9: the reflex stream of the replay, the page's scene 6 and the reflex results the
page shows. Each test is run against a deliberate defect by tools/n9_mutants.py. The
page itself is checked with the other scenes in test_n6_page.py."""

import copy
import json
import os

import numpy as np
import pytest

from config import Config
from experiments import n9_compare as C
from experiments import n9_record as N
from experiments import n9_results as P
from interface import replay as R
from interface.replay_reflex import BIN, ReflexRecorder
from sim.approach import fly_approach

CFG = Config()
CELL = dict(strength=24.0, radius=900.0, core=2000.0)            # not a scored approach


@pytest.fixture(scope="module")
def flown():
    rec = ReflexRecorder(CFG)
    on = fly_approach(90500, "full", CFG, recorder=rec, log=True, **CELL)
    off = fly_approach(90500, "full", CFG, log=True, **CELL)
    doc = {"schema": R.SCHEMA, "scene": {}, "runs": {"full": rec.run(on, "test")}}
    return on, off, doc, R.loads(R.dumps(doc))["runs"]["full"]


@pytest.fixture(scope="module")
def scene():
    return R.read(f"{N.DEST}/{N.SCENE}.json")


def test_recording_does_not_change_the_approach(flown):
    on, off = flown[0], flown[1]
    assert on == off and on["events"]


def test_streams_match_the_flight(flown):
    on, _, _, b = flown
    log, tr = b["reflex"]["log"], b["truth"]
    assert np.allclose(np.diff(log["t"]), 0.02) and np.allclose(np.diff(tr["t"])[:-1], 0.1)
    for v in on["log"]:
        i, k = R.at(log["t"], v["t"]), R.at(tr["t"], v["t"])
        assert (log["p_hazard"][i], log["p_cell"][i]) == pytest.approx((v["p"], v["cell"]), abs=1e-4)
        assert log["precision"][i] == pytest.approx(v["pi"], abs=1e-3)
        assert log["flying"][i] == (v["flying"] is not None) and log["detected"][i] == bool(v["detected"])
        assert (tr["x"][k], tr["h"][k], tr["V"][k]) == pytest.approx((v["s"], v["h"], v["V"]), abs=0.06)
        assert tr["ratio"][k] == pytest.approx(v["ratio"], abs=1e-3)


def test_the_choice_logged_is_the_one_made(flown):
    """An escape begins only where it beats going on at the price in the file."""
    m, E = flown[3]["reflex"]["meta"], flown[3]["reflex"]["maneuver"]
    assert E and all(m["price"] * (e["risk_on"] - e["risk_escape"]) > m["habit"] - 0.01 for e in E)
    log = flown[3]["reflex"]["log"]
    i = R.at(log["t"], E[0]["start"])
    assert (log["risk_on"][i], log["risk_escape"][i]) == (E[0]["risk_on"], E[0]["risk_escape"])


def test_the_belief_drawn_is_the_belief(flown):
    """The bars add up to P(a cell), and end up over the true centre."""
    b = flown[3]["reflex"]
    for t, p in zip(b["where"]["t"], b["where"]["p"]):
        assert sum(p) == pytest.approx(b["log"]["p_cell"][R.at(b["log"]["t"], t)], abs=3e-3)
    last = b["where"]["p"][R.at(b["where"]["t"], b["maneuver"][0]["end"])]
    assert abs((int(np.argmax(last)) + 0.5) * BIN - CELL["core"]) <= 1.5 * BIN


def test_wind_arrows_blow_out_and_down(flown):
    """Truth, on the page's grid: away from the axis along the ground, down over it."""
    w = np.array(flown[3]["meta"]["truth"]["wind"])
    low = w[(w[:, 1] == 60) & (np.abs(w[:, 0] - CELL["core"]) > 200)]
    assert (np.sign(low[:, 2]) == np.sign(low[:, 0] - CELL["core"]))[np.abs(low[:, 2]) > 0.01].all()
    assert (w[:, 3] <= 0).all() and w[np.argmin(w[:, 3]), 0] == CELL["core"]


def test_a_broken_reflex_stream_is_refused(flown):
    for spoil in (lambda f: f["log"]["flying"].__setitem__(slice(0, 50), [True] * 50),
                  lambda f: f["where"]["t"].pop(), lambda f: f["log"].pop("loss")):
        doc = copy.deepcopy(flown[2])
        spoil(doc["runs"]["full"]["reflex"])
        with pytest.raises(R.ReplayError):
            R.validate(doc)


# ------------------------------------------------------------------ scene 6
def test_the_scene_happened_as_written(scene):
    s = scene["scene"]
    assert s["event"] and s["predicted"] and s["main"] == "escapes"
    for m in s["moments"]:
        assert N.find(m["id"], scene["runs"]) == (m["run"], m["t"]) and N.holds(m["id"], scene["runs"], m["t"])
        assert not N.holds(m["id"], scene["runs"], m["t"] - 1.0)
    assert json.loads(json.dumps(N.describe(scene["runs"]))) == s


@pytest.mark.slow
def test_the_recording_is_the_fixture(scene):
    for a in N.AGENTS:
        out, _ = N.fly_one(a, recorder=False)
        rec = scene["runs"][a]
        assert rec["meta"]["truth"]["lowest"] == pytest.approx(out["low"], abs=1e-4)
        assert [e["start"] for e in rec["reflex"]["maneuver"]] == pytest.approx([e["start"] for e in out["events"]], abs=0.01)


# ------------------------------------------------------------------ results
@pytest.fixture(scope="module")
def scored():
    return json.load(open(os.path.join(C.RES, "n9_scores.json"), encoding="utf8"))


def test_the_scores_are_the_rows(scored):
    """The committed scores, written on Daniel's laptop, against a rescoring."""
    def same(a, b):
        if isinstance(a, dict):
            return set(a) == set(b) and all(same(a[k], b[k]) for k in a)
        if isinstance(a, list):
            return len(a) == len(b) and all(map(same, a, b))
        return a == pytest.approx(b) if isinstance(a, float) else a == b
    assert same(json.loads(json.dumps(C.score(C.rows()))), scored)


def test_page_results_match_the_scored_runs(scored):
    page = json.load(open(P.DEST, encoding="utf8"))
    assert page == json.loads(json.dumps(P.build()))
    for k, h in (("h1", "H9.1"), ("h3", "H9.3"), ("h4", "H9.4"), ("h7", "H9.7"), ("h8", "H9.8")):
        assert page["hypotheses"][k]["mean"] == pytest.approx(100 * scored[h]["mean"], abs=0.006)
        assert page["hypotheses"][k]["verdict"] == scored[h]["verdict"]
    A, sp = page["agents"], scored["spoiled"]
    assert (A["full"]["prevented"], A["full"]["caused"]) == (sp["saved"], sp["spoiled"])
    assert A["none"]["breaches"] - A["full"]["breaches"] == sp["saved"] - sp["spoiled"]
    for a in ("full", "detect", "none"):
        assert A[a]["margin_lost"] == round(100 * scored["shear"][a])
        core = [scored["H9.2"]["by"][o]["through"][a] for o in ("8.0", "10.0", "12.0")]
        assert A[a]["breaches"] == round(150 * sum(core))


def test_the_page_says_the_onset_test_was_not_passed(scored):
    page = json.load(open(P.DEST, encoding="utf8"))
    assert page["onset_test"] is (scored["H9.1"]["lo"] > 0 and scored["H9.2"]["verdict"] == "supported") is False
