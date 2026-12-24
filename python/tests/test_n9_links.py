"""N9 batch 3: the links between levels and the scored comparison
(model sec. 9; rulings cy, cz; hypotheses.md, "N9. Hypotheses")."""

import math

import numpy as np
import pytest

from config import Config
from experiments import n9_compare as C
from reflex.controller import engage_level
from reflex.regions import HazardShares, activation_report, logit
from sim import tour
from world.hazards import conflict_event

CFG = Config()
BASE = engage_level(CFG, CFG.reflex.theta_default)


# ------------------------------------------------------------ the downward link
def test_threshold_is_bayes():
    """Engaging at the region's level is engaging when P, re-weighted by the region's
    odds of a hazard, passes the ordinary level."""
    s = HazardShares(1, CFG)
    for _ in range(3):
        s.report(0, dict(hazard=0.8, cost=0.0))
    h = s.share(0)
    for p in np.linspace(0.02, 0.98, 97):
        odds = p / (1 - p) * h / (1 - h)                       # prior mean 1/2: even odds
        assert (odds / (1 + odds) > BASE) == (p > s.level(0))
    assert engage_level(CFG, s.theta(0)) == pytest.approx(s.level(0))


def test_low_where_traffic_means_trouble_high_where_it_does_not():
    s = HazardShares(3, CFG)
    assert s.level(0) == pytest.approx(BASE)
    for _ in range(6):
        s.report(0, dict(hazard=0.95, cost=1.0))
        s.report(1, dict(hazard=0.03, cost=0.0))
    assert s.level(0) < 0.5 * BASE and s.level(1) > 1.5 * BASE
    assert s.level(2) == pytest.approx(BASE)                    # nothing met there, nothing learned
    lo, hi = CFG.reflex.level_range
    for _ in range(500):
        s.report(0, dict(hazard=1.0, cost=0.0))
        s.report(1, dict(hazard=0.0, cost=0.0))
    assert s.level(0) == lo and s.level(1) == hi


def test_cut_arm_learns_and_says_nothing():
    s = HazardShares(1, CFG, link=False)
    for _ in range(6):
        s.report(0, dict(hazard=0.95, cost=0.3))
    assert s.level(0) == pytest.approx(BASE) and s.share(0) > 0.8 and s.costs[0] == pytest.approx(1.8)


def test_report_is_the_reflexes_own_view():
    """Two flights alike in all the agent saw and unlike in what really happened
    send the same report."""
    out = dict(peak_p=0.7, events=[dict(start=5.0, end=9.0, cause="inferred", maneuver="descend", then=[])],
               blind=1.5, cost=0.4, breach=False, hazard=True, nmac=False)
    a = activation_report(CFG, out)
    assert a == activation_report(CFG, dict(out, breach=True, hazard=False, nmac=True))
    assert a["hazard"] == 0.7 and a["seconds"] == 4.0 and a["cost"] == 0.4
    assert activation_report(CFG, dict(out, events=[]))["cost"] == 0.0


# ------------------------------------------------------------ the tour
def _fake(monkeypatch, peak=None):
    """Flights without flying: P peaks high for hazards, low for most passing traffic,
    and the reflex engages when that passes the level it was given."""
    calls = []

    def fly(e, agent, cfg, theta=None, grid=None, **kw):
        p = (0.9 if e.hazard else 0.45 if e.seed % 3 == 0 else 0.02) if peak is None else peak(e)
        level = engage_level(cfg, theta)
        calls.append((e.seed, level))
        ev = [dict(start=5.0, end=9.0, cause="inferred", maneuver="descend", then=[])] if p > level else []
        return dict(peak_p=p, events=ev, breach=e.hazard and level > 0.3, blind=0.0, cost=0.1)
    monkeypatch.setattr(tour, "fly_conflict", fly)
    return calls


def test_both_arms_meet_the_same_traffic_and_the_link_adapts(monkeypatch):
    calls = _fake(monkeypatch)
    flown = [{} for _ in tour.meetings(4, CFG)]
    cut, link = (tour.fly_tour(4, a, CFG, flown) for a in (False, True))
    assert [(r["region"], r["hazard"], r["onset"]) for r in cut] == [(r["region"], r["hazard"], r["onset"]) for r in link]
    assert len({r["level"] for r in cut}) == 1
    end = {r["region"]: r["level"] for r in link}
    assert end[tour.CONTESTED] < BASE < end[tour.OPEN]
    false = [sum(r["activated"] and not r["hazard"] for r in a) for a in (cut, link)]
    assert false[1] < false[0]
    assert len(calls) < 2 * len(cut)                            # some flights served both arms


def test_a_flight_is_reused_only_below_its_peak():
    quiet = dict(events=[], peak_p=0.3)
    assert tour.same_flight(quiet, 0.37, CFG) and not tour.same_flight(quiet, 0.2, CFG)
    assert not tour.same_flight(dict(events=[1], peak_p=0.1), 0.37, CFG)


def test_shares_are_the_ones_set():
    n = [[], []]
    for s in range(150):
        for g, e in tour.meetings(s, CFG):
            n[g].append(e.hazard)
    for g, share in enumerate(CFG.reflex.tour_shares):
        assert np.mean(n[g]) == pytest.approx(share, abs=0.04)
        assert len(n[g]) == 150 * CFG.reflex.tour_meetings / 2


@pytest.mark.slow
def test_a_reused_flight_is_the_flight():
    """What the comparison assumes to save time: with no engagement at a sensitive
    setting, the less sensitive ones, detection-only and no reflex fly the same."""
    from sim.reflex_flight import fly_conflict
    for seed in range(90000, 90012):
        e = conflict_event(seed, 12.0, False)
        a = fly_conflict(e, "full", tactical="no_info")
        if not a["events"] and a["peak_p"] > 1e-3:
            break
    assert not a["events"] and tour.same_flight(a, 0.6, CFG)
    for agent, theta in (("full", C.theta(0.6)), ("detect", None), ("none", None)):
        b = fly_conflict(e, agent, theta=theta, tactical="no_info")
        assert not b["events"] and (b["closest"], b["fuel"]) == (a["closest"], a["fuel"])


# ------------------------------------------------------------ scoring
def test_curve_starts_at_no_reflex_and_reads_between_settings():
    none = np.array([1, 1, 0, 0.0])
    H = {"full/a": np.array([1, 0, 0, 0.0]), "full/b": np.zeros(4)}
    P = {"full/a": np.array([0, 0, 0, 0, 1.0]), "full/b": np.array([1, 1, 0, 0, 1.0])}
    x, y = C.curve(H, P, list(H), none)
    assert x.tolist() == [0.0, 0.2, 0.6] and y.tolist() == [0.5, 0.75, 1.0]
    assert C.at(x, y, [0.0, 0.1, 0.4, 0.9]).tolist() == [0.5, 0.625, 0.875, 1.0]


def test_curves_are_compared_only_where_both_reach():
    """Full goes on to a false-activation rate of 0.6, detection-only stops at 0.2, equal
    up to there: no credit for what full does beyond."""
    none = np.array([1, 1, 1, 0, 0])
    H = {"full/a": np.array([1, 1, 0, 0, 0]), "full/b": np.zeros(5), "detect/a": np.array([1, 1, 0, 0, 0])}
    P = {"full/a": np.array([0, 0, 0, 0, 1]), "full/b": np.array([1, 1, 0, 0, 1]), "detect/a": np.array([0, 0, 0, 0, 1])}
    gap, share, top = C.roc_gap(H, P, none, "detect")
    assert top == pytest.approx(0.2) and gap == pytest.approx(0.0, abs=1e-12) and share == 1.0


def _rows(n=40, full=0.1, detect=0.4, none=0.5, twice=0):
    """Made-up results with known rates."""
    rng, R = np.random.default_rng(0), []

    def f(p, u, ev=1):
        return dict(breach=bool(u < p), lost_at_all=bool(u < p), events=[[5, 9, "inferred", "descend", []]] * ev,
                    low_V=80.0, cost=0.1)
    for s in range(n):
        for o in C.ONSETS:
            u = rng.random()
            R.append(dict(job=["onset", s, o], out=dict(full=f(full, u, 1 + (s < twice)), detect=f(detect, u), none=f(none, u, 0))))
        for x in (1, 0):
            u = rng.random()
            R.append(dict(job=["shear", s, x], out={k: f(p * x, u, x) for k, p in (("full", full), ("detect", detect), ("none", none))}))
            u, v = rng.random(2)
            out = {"none": f(none * x, u, 0)}
            for i, (a, b) in enumerate(zip(C.LEVELS, C.RANGES)):
                z = (6 - i) / 6
                out[f"full/{a}"] = f((none + (full - none) * z) * x, u, int(v < 0.3 * z))
                for k in C.DETECTORS:
                    out[f"{k}/{b}"] = f((none + (detect - none) * z) * x, u, int(v < 0.3 * z))
            R.append(dict(job=["roc", s, x], out=out))
        m = dict(region=0, hazard=False, activated=True, through=False)
        R.append(dict(job=["tour", s, 0], out=dict(cut=[m] * 3, link=[m] * 2)))
    return R


def test_scores_find_what_is_there():
    s = C.score(_rows())
    assert s["H9.1"]["verdict"] == s["H9.3"]["verdict"] == s["H9.4"]["verdict"] == s["H9.2"]["verdict"] == "supported"
    assert s["H9.1"]["mean"] == pytest.approx(0.3, abs=0.09)
    assert 0.05 < s["H9.4"]["mean"] < 0.3
    assert s["H9.5"]["false activations"]["mean"] == 1.0 and s["H9.5"]["hazards let through"]["verdict"] == "null shown"
    assert s["H9.8"]["verdict"] == "supported"                  # made up with one curve for both detectors
    assert s["H9.6"]["verdict"] == "supported" and s["spoiled"]["spoiled"] == 0


def test_the_roc_uses_the_right_baseline():
    """H9.4 is against the reactive detector; the vetoed one is scored beside it."""
    R = _rows()
    for r in R:
        if r["job"][0] == "roc":
            for k in list(r["out"]):
                if k.startswith("detect/"):
                    r["out"][k] = r["out"]["full/" + str(C.LEVELS[C.RANGES.index(None if "None" in k else float(k[7:]))])]
    assert C.score_roc(R)["mean"] > 0.05 and C.score_roc(R, "detect")["mean"] == 0.0


def test_scores_can_go_the_other_way():
    s = C.score(_rows(full=0.5, detect=0.1, twice=1))
    assert s["H9.1"]["verdict"] == s["H9.3"]["verdict"] == s["H9.4"]["verdict"] == s["H9.2"]["verdict"] == "opposite"
    assert s["H9.6"]["verdict"] == "opposite" and s["H9.6"]["more_than_once"] == 6
    same = C.score(_rows(full=0.3, detect=0.3))
    assert same["H9.1"]["verdict"] == "null shown" and same["H9.4"]["mean"] == 0.0


def test_onsets_of_one_seed_count_as_one():
    """Twice the onsets of the same traffic is not twice the evidence."""
    R = [r for r in _rows() if r["job"][0] == "onset" and r["job"][2] in C.CORE]
    d = C.cluster(R, "onset", lambda o: float(o["detect"]["breach"]))
    assert len(d) == 40 and set(np.round(d * 3).astype(int)) <= {0, 1, 2, 3}


def test_a_stopped_run_can_go_on(tmp_path, monkeypatch):
    """A line cut off when the laptop was closed is dropped and its event flown again."""
    monkeypatch.setattr(C, "Pool", _Inline)
    monkeypatch.setattr(C, "do", lambda job: dict(job=list(job), out={}, wall=1.0))
    p, todo = str(tmp_path / "r.jsonl"), [("onset", s, 6.0) for s in range(4)]
    C.run(1, p, todo[:2])
    with open(p, "a", encoding="utf8") as fh:
        fh.write('{"job": ["onset", 2, 6')
    C.run(1, p, todo)
    assert [r["job"][1] for r in C.rows(p)] == [0, 1, 2, 3]


class _Inline:
    def __init__(self, n):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def imap(self, f, jobs):
        return map(f, jobs)


def test_scored_seeds_are_not_the_pilots():
    seeds = {s if p != "tour" else s * 100 + 99 for p, s, _ in C.jobs()}
    assert max(seeds) < 90000 and len(set(map(str, C.jobs()))) == len(C.jobs())
