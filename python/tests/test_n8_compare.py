"""N8: the scoring of the scored runs, on made-up rows with known answers."""

import numpy as np
import pytest

from experiments import n8_compare as C
from tactical.agent import MODES


def made_up(p, seed=0, targets=(2.0, 2.0), dev=None, losses=(0, 0)):
    """Rows whose loss rates per agent are p, sharing one luck per seed."""
    rng, R = np.random.default_rng(seed), []
    luck = {k: rng.random(200) for k in ("encounter", "ordinary")}
    for kind, s, m in C.jobs():
        if kind == "mission":
            noise = rng.normal(0, 0.5)
            R.append(dict(set=kind, seed=s, mode=m, targets=round(targets[m == "cut"] + noise),
                          confirmed_true=1, confirmed_false=0, threat_dwell=0.0, fuel_margin=1.0,
                          failure=False, met=2, lost=losses[m == "cut"] * (s % 2)))
        else:
            R.append(dict(set=kind, seed=s, mode=m, lost=bool(luck[kind][s] < p[m]), closest=1.0,
                          deviation=(dev or {}).get(m, 500.0), extra_fuel=0.1, loss_share=0.0 if s % 2 else 0.5))
    return R


def test_a_clear_win_is_supported_and_credited():
    S = C.score(made_up(dict(full=0.05, no_info=0.20, mli=0.25, rule=0.40)))
    assert S["H8.1"]["verdict"] == S["H8.2"]["verdict"] == S["H8.4"]["verdict"] == "supported"
    assert S["spec: fewer losses than both baselines"] is True
    assert S["bet"]["winner"] == "Daniel (information)"
    assert S["H8.2"]["mean"] == pytest.approx(S["H8.3"]["mean"] + S["H8.4"]["mean"])
    assert not S["H8.1"]["bought"]


def test_a_win_that_flees_is_called_bought():
    S = C.score(made_up(dict(full=0.05, no_info=0.05, mli=0.25, rule=0.40), dev=dict(full=900.0)))
    assert S["H8.1"]["verdict"] == "supported" and S["H8.1"]["bought"]
    assert S["bet"]["winner"] == "Claude (risk)"


def test_one_baseline_is_not_enough():
    S = C.score(made_up(dict(full=0.20, no_info=0.20, mli=0.20, rule=0.40)))
    assert S["H8.1"]["verdict"] == "supported" and S["H8.2"]["verdict"] == "null shown"
    assert S["spec: fewer losses than both baselines"] is False
    assert S["H8.2"]["bound"] == pytest.approx(1 - 0.025 ** (1 / 200))      # no seed differs


def test_the_wrong_direction_is_called_opposite():
    S = C.score(made_up(dict(full=0.40, no_info=0.20, mli=0.20, rule=0.20)))
    assert S["H8.1"]["verdict"] == S["H8.4"]["verdict"] == "opposite"


def test_the_four_verdicts_at_their_edges():
    d = np.r_[np.ones(30), np.zeros(170)]
    assert C.verdict(d, 0.10)["verdict"] == "supported"
    few = np.r_[np.ones(3), -np.ones(3), np.zeros(194)]
    assert C.verdict(few, 0.10)["verdict"] == "null shown"
    many = np.r_[np.ones(50), -np.ones(45), np.zeros(105)]
    assert C.verdict(many, 0.10)["verdict"] == "inconclusive"
    assert C.verdict(np.zeros(20), 0.10)["verdict"] == "inconclusive"       # bound 17%


def test_the_link_is_judged_on_targets_and_losses():
    """Ruling cm: either may carry the spec test, and a trade is called one."""
    p, passes = dict.fromkeys(MODES, 0.1), "spec: cutting the link worsens a named metric"
    for targets, losses, vt, vl, ok, trade in (
            ((3.0, 2.0), (0, 0), "supported", "null shown", True, False),
            ((2.0, 3.0), (1, 0), "opposite", "opposite", False, False),
            ((2.0, 3.0), (0, 1), "opposite", "supported", True, True)):
        S = C.score(made_up(p, targets=targets, losses=losses))
        assert (S["H8.6 targets"]["verdict"], S["H8.6 losses"]["verdict"]) == (vt, vl)
        assert S[passes] is ok and S["H8.6 is a trade"] is trade


def test_two_link_metrics_share_the_error_rate():
    d = np.random.default_rng(2).normal(0.0, 1.0, 100)
    d += 2.1 * d.std() / 10 - d.mean()                          # 2.1 standard errors above 0
    assert C.verdict(d, 0.25)["verdict"] == "supported"         # past 1.96
    assert C.verdict(d, 0.25, level=C.LINK_LEVEL)["verdict"] == "inconclusive"   # short of 2.24
    S = C.score(made_up(dict.fromkeys(MODES, 0.1), losses=(0, 0)))
    assert S["H8.6 losses"]["bound"] == pytest.approx(1 - 0.0125 ** (1 / 100))


def test_no_peeking():
    R = made_up(dict.fromkeys(MODES, 0.1))
    with pytest.raises(SystemExit, match="missing"):
        C.score(R[:-1])
    with pytest.raises(SystemExit, match="repeated"):
        C.score(R + R[:1])


def test_interval_agrees_with_h59s_and_keeps_halves_apart():
    from experiments.n5_sweep import boot_ci
    d = np.random.default_rng(1).normal(0.1, 1.0, 200)
    assert C.interval(d) == pytest.approx(boot_ci(d), abs=0.02)
    split = np.r_[np.ones(100), np.zeros(100)]                  # all the spread is between halves
    m, lo, hi = C.interval(split, np.r_[np.zeros(100), np.ones(100)])
    assert (m, lo, hi) == (0.5, 0.5, 0.5)


def test_runs_give_every_field_the_scoring_reads():
    """One short run of each kind, on pilot seeds; outcomes are not looked at."""
    m = C.mission_run(1000, "link", max_time=60.0)
    assert {"targets", "confirmed_true", "confirmed_false", "threat_dwell", "fuel_margin", "failure",
            "lost", "met"} <= set(m)
    e = C.encounter_run(1000, "rule", ordinary=True)
    assert e["set"] == "ordinary" and {"lost", "deviation", "extra_fuel", "closest", "loss_share"} <= set(e)
