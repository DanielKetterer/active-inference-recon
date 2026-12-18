"""N4 fixture scenes, scored against the predictions fixed in
documentation/hypotheses.md (H4.1 to H4.6) before any planner code ran.

Marked `scene`: the full protocol (10 seeds) takes about an hour on two
cores. N4_SCENE_SEEDS sets the seed count. `python -m experiments.n4_scenes`
runs the same protocol and writes documentation/results/n4_scenes.jsonl.

A prediction that fails is reported, not tuned (spec rule 8). Each test
below asserts the pre-registered prediction, so a failing test here is a
failed hypothesis, and documentation/milestone_notes.md says so."""

import os

import numpy as np
import pytest

from experiments.n4_scenes import run_case

SEEDS = int(os.environ.get("N4_SCENE_SEEDS", "10"))
pytestmark = pytest.mark.scene


def _runs(case):
    return [run_case((case, s)) for s in range(SEEDS)]


@pytest.mark.xfail(strict=True, reason=(
    "Not supported, 0/10 (Dec 18 2026). The agent calibrates with GPS by Sweeping at base in 10/10; its Orbits come inside the zone, after a Landmark fix (7/10)."))
def test_H4_1_orbits_before_entering_the_zone():
    k = sum(r["orbit_before_entry"] for r in _runs("H4.1"))
    assert k >= 0.8 * SEEDS


@pytest.mark.xfail(strict=True, reason=(
    "Not supported, 0/10. First action Sweep at base in 10/10; Landmark then Orbit inside the zone in 9/10."))
def test_H4_2_orbits_before_entering_the_zone_without_flow():
    k = sum(r["orbit_before_entry"] for r in _runs("H4.2"))
    assert k >= 0.8 * SEEDS


@pytest.mark.xfail(strict=True, reason=(
    "Not supported as worded, 0/10: it Sweeps first in 10/10, as in H4.1. Same behaviour with or without the zone, so early calibration is intrinsic."))
def test_H4_3_orbits_early_even_with_no_zone():
    k = sum(r["orbit_in_first3"] for r in _runs("H4.3"))
    assert k >= 0.8 * SEEDS


@pytest.mark.xfail(strict=True, reason=(
    "Failed as predicted: threat dwell and P(fuel short) are 0 for both agents. The certainty-equivalent agent's true position error is higher in 9/10 seeds (+43 m mean)."))
def test_H4_4_certainty_equivalent_has_more_threat_or_fuel_risk():
    f, c = _runs("H4.4_full"), _runs("H4.4_ce")
    dthr = np.mean([b["threat_dwell"] - a["threat_dwell"] for a, b in zip(f, c)])
    dpf = np.mean([b["p_fuel_short_end"] - a["p_fuel_short_end"] for a, b in zip(f, c)])
    assert dthr > 0 or dpf > 0


def test_H4_5_no_landmark_detour_with_flow():
    k = sum(r["landmark_before_threat"] for r in _runs("H4.5"))
    assert k <= 0.2 * SEEDS


@pytest.mark.xfail(strict=True, reason=(
    "Not supported, 0/10. No decision comes within 4.5 km of the threat edge and in-zone sigma stays under 30 m, so the threat term never engages."))
def test_H4_6_landmark_detour_without_flow_comes_from_the_covariance():
    rs = _runs("H4.6")
    k = sum(r["landmark_before_threat"] for r in rs)
    assert k >= 0.5 * SEEDS
    flips = [r["flip_without_covariance"] for r in rs if r["flip_without_covariance"] is not None]
    assert flips and all(flips)
