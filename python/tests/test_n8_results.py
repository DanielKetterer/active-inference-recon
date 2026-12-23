"""N8: the traffic results the page shows are the scored runs', scored the
pre-registered way (python/experiments/n8_results.py)."""

import json
import os

import pytest

from experiments import n8_compare as C
from experiments import n8_results as N

RES = os.path.join(os.path.dirname(__file__), "..", "..", "documentation", "results")


@pytest.fixture(scope="module")
def scored():
    return json.load(open(os.path.join(RES, "n8_scores.json"), encoding="utf8"))


def test_the_scores_are_the_rows(scored):
    """The committed scores, written on Daniel's laptop, against a rescoring."""
    again = json.loads(json.dumps(C.score(C.rows())))
    assert set(again) == set(scored)
    for k, v in again.items():
        if isinstance(v, dict) and "verdict" in v:
            assert v["verdict"] == scored[k]["verdict"]
            assert (v["mean"], v["lo"], v["hi"]) == pytest.approx((scored[k]["mean"], scored[k]["lo"], scored[k]["hi"]))


def test_page_results_match_the_scored_runs(scored):
    page = json.load(open(N.DEST, encoding="utf8"))
    assert page == json.loads(json.dumps(N.build()))
    for k, h in N.PARTS.items():
        assert page["hypotheses"][k]["mean"] == pytest.approx(100 * scored[h]["mean"])
        assert page["hypotheses"][k]["verdict"] == scored[h]["verdict"]
    assert page["agents"]["full"]["losses"] == round(200 * scored["rates"]["full"])
    M = [r for r in C.rows() if r["set"] == "mission" and r["failure"]]
    assert page["missions"]["failed_with_fuel"] == sum(r["threat_dwell"] > 300 and r["fuel_margin"] > -10 for r in M)


def test_the_page_says_the_spec_tests_were_not_passed(scored):
    """Both halves must be supported for the first; either metric for the second."""
    page = json.load(open(N.DEST, encoding="utf8"))
    assert page["beats_both"] is (scored["H8.1"]["lo"] > 0 and scored["H8.2"]["lo"] > 0) is False
    assert page["link_helps"] is (scored["H8.6 targets"]["lo"] > 0 or scored["H8.6 losses"]["lo"] > 0) is False
