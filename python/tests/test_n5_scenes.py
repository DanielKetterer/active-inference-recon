"""N5 threat-drift scenes, scored against the predictions fixed in
documentation/hypotheses.md (H5.1 to H5.3) before any N5 run.

Marked `scene`: 40 runs, about 10 minutes on two cores. N5_SCENE_SEEDS sets
the seed count. `python -m experiments.n5_scenes` runs the same protocol and
writes documentation/results/n5_scenes.jsonl. A failed prediction is
reported, not tuned (spec rule 8)."""

import os

import numpy as np
import pytest

from experiments.n5_scenes import run_case

SEEDS = int(os.environ.get("N5_SCENE_SEEDS", "10"))
pytestmark = pytest.mark.scene


def _runs(case):
    return [run_case((case, s)) for s in range(SEEDS)]


@pytest.fixture(scope="module")
def drift_full():
    return _runs("drift_full")


def test_H5_1_certainty_equivalent_drifts_into_the_threat(drift_full):
    ce = _runs("drift_ce")
    assert sum(r["threat_dwell"] > 0 for r in ce) >= 0.6 * SEEDS
    assert sum(r["threat_dwell"] == 0 for r in drift_full) >= 0.8 * SEEDS
    assert np.mean([r["threat_dwell"] for r in ce]) > np.mean([r["threat_dwell"] for r in drift_full])


def test_H5_2a_full_agent_fixes_or_keeps_margin(drift_full):
    k = sum(r["landmark_before_threat"] or r["min_edge_belief"] >= 1500 for r in drift_full)
    assert k >= 0.8 * SEEDS


@pytest.mark.xfail(strict=True, reason=(
    "Not supported, 0/10 (Dec 18 2026). The Landmark decision comes near base, with the threat beyond the 3-primitive horizon, so C_threat is ~0 there; IG_nav drives it. The full agent avoids the threat by calibrating (a GPS orbit 1 km south of base, then the Landmark), not through the covariance in C_threat."))
def test_H5_2b_landmark_is_driven_by_the_covariance(drift_full):
    fl = [r["flip_without_covariance"] for r in drift_full
          if r["flip_without_covariance"] is not None]
    assert fl and all(fl)


def test_H5_3_mirror_control_has_no_exposure():
    for case in ("mirror_full", "mirror_ce"):
        assert sum(r["threat_dwell"] == 0 for r in _runs(case)) >= 0.8 * SEEDS
