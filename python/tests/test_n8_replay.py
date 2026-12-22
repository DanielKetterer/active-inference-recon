"""N8: the tactical stream of the replay, and the page's scene 5. Each test is
run against a deliberate defect by tools/n8_mutants.py. The page itself is
checked with the other scenes in test_n6_page.py."""

import copy
import json

import numpy as np
import pytest

from config import Config
from experiments import n8_record as N
from interface import replay as R
from interface.replay_traffic import FAN, TERMS, TrafficRecorder
from sim.encounter import fly
from tactical.planner import CONTINUE, in_view
from world.traffic import encounter_group

CFG = Config()


@pytest.fixture(scope="module")
def flown():
    """A short flight past two or three intruders, not a scored seed."""
    def go(rec):
        return fly([e.intruder(CFG) for e in encounter_group(1003, CFG)], "full", CFG, 1003, duration=9.0,
                   log=True, recorder=rec)
    rec = TrafficRecorder(CFG, 1003)
    on, off = go(rec), go(None)
    doc = {"schema": R.SCHEMA, "scene": {}, "runs": {"full": rec.run(on, "test")}}
    return on, off, rec, doc, R.loads(R.dumps(doc))["runs"]["full"]


@pytest.fixture(scope="module")
def scene():
    return R.read(f"{N.DEST}/{N.SCENE}.json")


@pytest.fixture(scope="module")
def pair():
    """The scene's encounter on an unscored seed, recorded now by both agents."""
    runs = {}
    for mode in N.AGENTS:
        rec = TrafficRecorder(CFG, 1001)
        out = fly(N.F.intruder(CFG), mode, CFG, 1001, duration=15.0, recorder=rec)
        runs[mode] = rec.run(out, "test")
    return R.loads(R.dumps({"schema": R.SCHEMA, "scene": {}, "runs": runs}))


def test_recording_does_not_change_the_encounter(flown):
    on, off = flown[0], flown[1]
    for k in ("lost", "closest", "deviation", "extra_fuel", "refused"):
        assert on[k] == off[k], k
    assert [v["own"] for v in on["log"]] == [v["own"] for v in off["log"]]
    assert [v["prim"] for v in on["log"]] == [v["prim"] for v in off["log"]]


def test_streams_match_the_flight(flown):
    on, _, _, _, b = flown
    tac = b["tactical"]
    assert tac["t"] == pytest.approx([v["t"] for v in on["log"]]) and tac["built"]
    assert np.allclose(np.diff(b["truth"]["t"][:-1]), 0.5) and b["truth"]["t"][-1] == pytest.approx(8.9)
    held = 0
    for i, v in enumerate(on["log"]):
        assert tac["own"][i][:2] == pytest.approx(v["own"][:2], abs=0.06)
        if v["mu"] is not None:
            assert tac["intent"][i][0] == pytest.approx(v["mu"], abs=1e-4)
            held += 1
        a = b["traffic"]["intruders"][0]
        k = R.at(b["traffic"]["t"], v["t"])
        assert (a["x"][k], a["y"][k]) == pytest.approx(v["intruder"][:2], abs=0.06)
        assert a["in_view"][k] == v["seen"]
    assert held > 4 and len(b["traffic"]["intruders"]) >= 2


def test_every_decision_is_logged_with_the_terms_that_made_it(flown):
    on, _, _, _, b = flown
    tac, scored = b["tactical"], 0
    assert [p["t"] for p in tac["plans"]] == pytest.approx(np.arange(0, 9, 1.5))
    for p, r in zip(tac["plans"], tac["separation_risk"]):
        flown_then = next(v["prim"] for v in on["log"] if v["t"] >= p["t"] - 1e-6)
        assert p["action"] == flown_then
        if p["chosen"] is None:
            continue
        scored += 1
        assert p["chosen"]["plan"][0] == p["action"] == p["picks"]["full"]["action"]
        assert r["chosen"] == p["chosen"]["p_loss"]
        for q in [p["chosen"], *p["top"]]:
            assert set(q["terms"]) == set(TERMS)
            assert sum(q["terms"].values()) == pytest.approx(q["G"], abs=3e-4)
        G = [q["G"] for q in p["top"]]
        assert G == sorted(G) and p["chosen"]["G"] <= G[0] + CFG.tactical.commit_margin + 1e-3
        assert p["picks"]["no_info"]["terms"]["information"] == 0.0
        assert "terms" not in p["picks"]["rule"]
    assert scored >= 3


def test_picks_are_what_the_other_agents_would_fly(scene, pair):
    """Until the two flights part they hold one belief, so what each recording
    says the other agent would do is what the other agent did."""
    for doc in (scene, pair):
        full, rule = (doc["runs"][k]["tactical"] for k in N.AGENTS)
        turns = 0
        for a, b in zip(full["plans"], rule["plans"]):
            assert a["picks"]["rule"]["action"] == b["action"] and b["picks"]["full"]["action"] == a["action"]
            turns += b["action"] != CONTINUE
            if a["action"] != b["action"]:
                break
        assert turns
        for p in rule["plans"]:                             # and its own pick is always what it flew
            assert p["picks"]["rule"]["action"] == p["action"]


def test_in_view_follows_the_nose(pair):
    """The rule turns away here, so the start heading gives another answer."""
    run, lost = pair["runs"]["rule"], 0
    a, tr = run["traffic"]["intruders"][0], run["truth"]
    for i in range(len(tr["t"])):
        off = np.arctan2(a["y"][i] - tr["y"][i], a["x"][i] - tr["x"][i]) - tr["psi"][i]
        off = abs(np.arctan2(np.sin(off), np.cos(off)))
        if abs(off - CFG.sensors.traffic_half_fov) > 2e-3:
            assert a["in_view"][i] == (off < CFG.sensors.traffic_half_fov)
            lost += not a["in_view"][i]
    assert lost > 3


@pytest.mark.parametrize("which, t0", [("scene", 25.0), ("pair", 12.0)])
def test_fan_shows_where_each_intent_leads(which, t0, request):
    scene = request.getfixturevalue(which)
    tac = scene["runs"]["full"]["tactical"]
    k = R.at(tac["t"], t0)
    tr = tac["tracks"][k][0]
    legs = np.array(tr["fan"])                              # (intent, step, xy)
    assert legs.shape == (4, len(FAN), 2)
    v = np.diff(np.concatenate([np.full((4, 1, 2), (tr["x"], tr["y"])), legs], 1), axis=1)
    a, b = v[:, :-1], v[:, 1:]
    turn = (a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]).mean(1) / (np.linalg.norm(v, axis=2).mean(1) ** 2)
    names = tac["meta"]["intents"]
    assert turn[names.index("left")] > 0.05 and turn[names.index("right")] < -0.05
    assert abs(turn[names.index("straight")]) < 0.01
    if which == "pair":
        return
    # the true intruder, which holds its left turn, is near the end of that leg
    a, t = scene["runs"]["full"]["traffic"], tac["t"][k] + 10
    i = R.at(a["t"], t)
    end = np.array([a["intruders"][0][c][i] for c in "xy"])
    miss = np.linalg.norm(legs[:, 1] - end, axis=1)
    assert names[int(np.argmin(miss))] == "left" and miss.min() < 200


def test_the_scene_is_the_scored_flight(scene):
    """Truth against the scored rows, and the block against the runs."""
    was = {r["mode"]: r for r in N.scored() if r["seed"] == N.SEED}
    for k, run in scene["runs"].items():
        assert run["meta"]["truth"]["lost_separation"] == was[k]["lost"]
        assert run["meta"]["truth"]["deviation"] == pytest.approx(was[k]["deviation"], abs=0.06)
        prims = [p["action"] for p in run["tactical"]["plans"]]
        ts = [p["t"] for p in run["tactical"]["plans"]]
        assert [prims[R.at(ts, t)] for t in range(40)] == was[k]["prims"]
        for i, t in enumerate(run["traffic"]["t"]):
            a = run["traffic"]["intruders"][0]
            d = [a["x"][i] - run["truth"]["x"][i], a["y"][i] - run["truth"]["y"][i]]
            assert a["distance"][i] == pytest.approx(np.hypot(*d), abs=0.3)
            off = np.arctan2(d[1], d[0]) - run["truth"]["psi"][i]
            if abs(abs(np.arctan2(np.sin(off), np.cos(off))) - CFG.sensors.traffic_half_fov) > 2e-3:
                assert a["in_view"][i] == bool(in_view(CFG, d[0], d[1], a["above"][i], run["truth"]["psi"][i]))
    assert scene["scene"] == json.loads(json.dumps(N.describe(scene["runs"])))
    assert scene["scene"]["report"]["held"] == {"full": 10, "no_info": 10, "mli": 10, "rule": 0}


def test_every_moment_satisfies_its_words_and_nearby_frames_do_not(scene):
    for m in scene["scene"]["moments"]:
        assert m["happened"] and N.holds(m["id"], scene["runs"], m["t"])
        for dt in (-2.0, 2.0):
            assert not N.holds(m["id"], scene["runs"], m["t"] + dt), (m["id"], dt)


def test_reader_refuses_a_broken_tactical_stream(flown):
    good = json.loads(R.dumps(flown[3]))

    def refuses(change, match):
        bad = copy.deepcopy(good)
        change(bad["runs"]["full"])
        with pytest.raises(R.ReplayError, match=match):
            R.loads(json.dumps(bad))
    refuses(lambda r: r["tactical"]["intent"].pop(), "per sweep")
    refuses(lambda r: r["tactical"]["intent"][-1].pop(), "without its intent")
    refuses(lambda r: r["tactical"]["separation_risk"][1].update(t=9.0), "differ in time")
    refuses(lambda r: r["tactical"]["own"].clear(), "per sweep")
    refuses(lambda r: r["traffic"]["intruders"][0]["x"].pop(), "traffic")
    refuses(lambda r: r.pop("traffic"), "traffic")
    refuses(lambda r: r["truth"].pop("h"), "columns")


def test_the_rule_has_no_plan_risk(scene):
    tac = scene["runs"]["rule"]["tactical"]
    assert all(r["chosen"] is None for r in tac["separation_risk"]) and not any(p["top"] for p in tac["plans"])
    assert {p["action"] for p in tac["plans"]} > {CONTINUE}
