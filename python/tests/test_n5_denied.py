"""N5: H5.6, scene 1 as a new hypothesis (documentation/hypotheses.md).
Marked `scene`: 80 short runs, about 8 minutes on two cores. H5.6b is
asserted as written; its substance failed (the agent exits by the side edge
at 8 km), which hypotheses.md records."""

import os

import pytest

from experiments.n5_denied import run_case

SEEDS = int(os.environ.get("N5_SCENE_SEEDS", "10"))
pytestmark = pytest.mark.scene


def _k(f, mode):
    return sum(run_case((f"{f}:{mode}", s))["stepped_out"] for s in range(SEEDS))


def test_H5_6a_steps_out_when_the_edge_is_near():
    assert _k("denied_launch_1", "full") >= 0.8 * SEEDS
    assert _k("denied_launch_3", "full") >= 0.5 * SEEDS


def test_H5_6b_stops_stepping_out_far_away_as_written():
    ks = [_k(f"denied_launch_{d}", "full") for d in (1, 3, 5, 8)]
    assert all(a >= b for a, b in zip(ks, ks[1:])) and ks[-1] <= 0.2 * SEEDS


def test_H5_6c_certainty_equivalent_never_steps_out():
    for d in (1, 3, 5, 8):
        assert _k(f"denied_launch_{d}", "ce") <= 0.1 * SEEDS
