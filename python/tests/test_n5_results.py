"""N5: the results the page shows are the sweep file's, computed the
pre-registered way (python/experiments/n5_results.py)."""

import json
import os

import numpy as np

from experiments import n5_results as N

FILE = os.path.join(os.path.dirname(__file__), "..", "..", "web", "replays", "n5_results.json")


def test_page_results_match_the_sweep_file():
    """Recomputes every number from the committed sweep file; the committed
    results file must equal it exactly."""
    assert json.load(open(FILE, encoding="utf8")) == json.loads(json.dumps(N.build()))


def test_verdict_rules_are_the_pre_registered_ones():
    assert N.verdict(1.0, 0.1, 2.0) == "supported"
    assert N.verdict(0.1, 0.0, 0.4) == "inconclusive"        # touching 0 is not excluding it
    assert N.verdict(-0.1, -0.3, 0.1) == "not supported"     # wrong sign
    assert N.verdict(0.0, 0.0, 0.0) == "not supported"       # no effect at all
    assert N.verdict(-1.0, -2.0, -0.5) == "not supported"
