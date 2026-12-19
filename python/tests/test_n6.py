"""Regression checks against the frozen simulation records. Never fly a mission."""
import json
import pytest

from demos.demo_n6 import archive, build, records, sweep_frames


def test_sweep_kinds():
    cells = [(0, 0), (0, 0), (0, 1), (0, 0)]
    events = sweep_frames(cells)
    assert [e["kind"] for e in events] == ["new", "same", "new", "back"]
    assert [e["visits"] for e in events] == [1, 2, 1, 3]
    assert sweep_frames([]) == []
    with pytest.raises(ValueError):
        sweep_frames([(20, 3)])


def test_complete_results():
    a = archive()
    assert a["available"] == 119
    assert [a["paired"].count(0), sum(d > 0 for d in a["paired"]),
            sum(d < 0 for d in a["paired"])] == [10, 3, 7]
    expected = {"full": (30, 1023, 179, 124), "goal_only": (39, 968, 216, 74),
                "ce": (38, 987, 198, 82), "lawnmower": (17, 0, 0, 0)}
    for agent, counts in expected.items():
        s = a["stats"][agent]
        assert (s["detected"], s["sweeps"], s["same"], s["back"]) == counts
        for idx, r in enumerate(a["grid"][agent]):
            assert r["seed"] == idx
            cells = [(f["x"], f["y"]) for f in r["frames"]]
            assert r["same"] + r["back"] == len(cells) - len(set(cells))
    assert sum(len(r) for r in a["scenes"].values()) == 110
    assert a["scenes"]["drift_ce"][0]["sampled"]
    assert not a["scenes"]["H4.1"][0]["sampled"]


def test_incomplete_archive(tmp_path):
    f = tmp_path / "records.jsonl"
    row = '{"agent":"full","seed":0}\n'
    f.write_text(row)
    with pytest.raises(ValueError, match="missing"):
        records(tmp_path, "records", "agent", ["full"], 2)
    f.write_text(row * 2)
    with pytest.raises(ValueError, match="duplicate"):
        records(tmp_path, "records", "agent", ["full"], 2)


def test_embedded_data(tmp_path):
    html = build(tmp_path / "replay.html").read_text(encoding="utf8")
    raw = html.split('id="archive">', 1)[1].split('</script>', 1)[0]
    assert json.loads(raw) == archive()
    assert "Infinity" not in raw and "__ARCHIVE__" not in html


def test_teaching_clips():
    from demos.demo_n6 import teaching_runs

    runs = teaching_runs()
    assert len(runs) == 8
    for fixture, end in (("denied_launch_3", 779), ("calibrate_edge", 1650)):
        for mode in ("full", "full_early", "goal_only", "ce"):
            r = runs[f"{fixture}_{mode}"]
            assert (r["fixture"], r["mode"], r["seed"]) == (fixture, mode, 0)
            f = r["frames"]
            assert f["t"] == list(range(end + 1))
            assert all(len(series) == end + 1 for series in f.values())
            assert all(x > 0 and y > 0 and x*y >= z*z
                       for x, y, z in zip(f["xx"], f["yy"], f["xy"]))
            for events in (r["decisions"], r["looks"]):
                times = [v["t"] for v in events]
                assert times == sorted(set(times)) and 0 <= times[0] <= times[-1] <= end
            assert r["decisions"][0]["t"] == 0
            assert all(0 <= x < 20 and 0 <= y < 20 and 0 <= p <= 1
                       for look in r["looks"] for x, y, p in look["cells"])
            changes = [i for i in range(1, end+1) if f["gps"][i] != f["gps"][i-1]]
            # Every pilot must actually reach the high-prior search area.
            sweeps = [d for d in r["decisions"] if d["chosen"] == "Sweep"]
            assert sweeps and r["looks"]
            assert r["decisions"][-1]["chosen"] == "Return"
            start = int(sweeps[0]["t"])
            col, row = int(f["mx"][start]//r["cell"]), int(f["my"][start]//r["cell"])
            assert r["prior"][row][col] >= .5
            assert f["my"][start] - r["base"][1] > 33000
            if fixture == "denied_launch_3":
                assert changes[0] == (93 if mode == "full_early" else 232)
                assert len(sweeps) == 1
                if mode == "full":
                    assert (col, row) == (10, 16) and sweeps[0]["t"] == 346.7
                    assert all(d["chosen"] == "Transit N" for d in r["decisions"][:12])
                if mode == "full_early":
                    assert (col, row) == (10, 16) and sweeps[0]["t"] == 500.4
            else:
                assert (col, row) == (11, 13)
                assert changes[0] == (236 if mode.startswith("full") else 226)
                assert len(sweeps) >= 3


def test_teaching_plan_scores():
    from demos.demo_n6 import teaching_runs

    for r in teaching_runs().values():
        for d in r["decisions"]:
            options = d["options"]
            ps = {o["action"]: o["p"] for o in options}
            assert len(ps) == len(options) >= 1
            if len(ps) == 1:
                assert ps == {"Return": 1}
            assert sum(ps.values()) == pytest.approx(1, abs=1e-12)
            assert ps[d["chosen"]] > 0
            assert list(ps.values()) == sorted(ps.values(), reverse=True)
            for o in options:
                assert o["plan"][0] == o["action"] and o["count"] >= 1
                assert 0 <= o["q"] <= o["p"] + 1e-12 <= 1 + 2e-12
                assert o["plan"][-1] == "Return"
                assert o["plan"] == ["Return"] or "Sweep" in o["plan"]
                terms = o["terms"]
                assert terms["c_time"] == 0
                if not r["mode"].startswith("full"):
                    assert terms["ig_nav"] == terms["ig_search"] == 0
                costs = sum(terms[k] for k in ("c_threat", "c_fuel", "c_shadow",
                                                "c_timely", "c_forfeit", "c_time"))
                gains = sum(terms[k] for k in ("ig_nav", "ig_search", "u_confirm",
                                                "u_detect", "v_togo"))
                assert o["G"] == pytest.approx(costs - gains, abs=1e-10)


def test_play_export(tmp_path):
    import base64
    import subprocess
    import shutil
    from demos.demo_n6 import ROOT, game_data

    raw = game_data()
    assert raw in build(tmp_path / "game.html").read_text()
    data = json.loads(raw)
    assert set(data["scenes"]) == {"calibrate_edge", "landmark_detour", "reacquire_gps", "headwind_fuel"}
    assert len(base64.b64decode(data["inputs"])) == 32000 * 14 * 4
    for sc in data["scenes"].values():
        assert set(sc["runs"]) == {"full", "full_early", "ce", "goal_only"}
        assert sc["fuel_budget"] == 65
        for actions in sc["runs"].values():
            assert len(actions) <= data["turns"] + 1
            assert all(a in range(12) for a in actions[:-1])
            assert actions[-1] == 12
    if shutil.which("node"):
        subprocess.run(["node", str(ROOT / "web/check_play.cjs")], check=True)
