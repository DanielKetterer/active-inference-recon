"""N6: the recorded scenes against their pre-registration (hypotheses.md,
"N6 scenes"). Reads the recordings; flies nothing."""

import gzip
import os
import re

import pytest

from experiments import n6_scenes as N
from interface import replay as R

MAX_TRANSFER = 3_000_000                       # bytes per scene, gzipped as a web host sends it
FALLBACK = {"scene2": "closest", "scene3": "widest"}


def path(name):
    return os.path.join(N.DEST, name + ".json")


@pytest.fixture(scope="module", params=list(N.SCENES))
def scene(request):
    return request.param, R.read(path(request.param))


def test_recording_is_the_registered_flight(scene):
    name, doc = scene
    S = N.SCENES[name]
    assert set(doc["runs"]) == set(N.AGENTS)
    for mode, run in doc["runs"].items():
        m = run["meta"]
        assert (m["scenario"], m["seed"], m["decide"], m["agent"]) == \
            (S["fixture"], S["seed"], S["decide"], mode)
        assert re.fullmatch(r"[0-9a-f]{40}", m["provenance"]["commit"])
    text = open(os.path.join(N.ROOT, "documentation", "hypotheses.md"), encoding="utf8").read()
    section = text.split("## N6 scenes", 1)[1]
    assert f"`{S['fixture']}`" in section
    assert all(f"`{k}`" in section for k in S["moments"])


def test_scene_block_follows_from_the_runs(scene):
    name, doc = scene
    assert N.describe(name, doc["runs"]) == doc["scene"]


def test_every_moment_satisfies_its_predicate_and_nearby_frames_do_not(scene):
    name, doc = scene
    for m in doc["scene"]["moments"]:
        if m["t"] is None:
            continue
        k = m["id"] if m["happened"] else FALLBACK[name]
        assert N.holds(k, doc["runs"], m["t"]), (k, m["t"])
        off = [t for t in (m["t"] - 20.0, m["t"] + 20.0)
               if 0 <= t < doc["runs"][m["run"]]["truth"]["t"][-1]]
        assert off and not all(N.holds(k, doc["runs"], t) for t in off), k


def test_truth_is_on_the_two_hertz_grid(scene):
    for run in scene[1]["runs"].values():
        assert all(abs(2 * t - round(2 * t)) < 0.021 for t in run["truth"]["t"][:-1])


def test_the_reference_agent_scores_no_information(scene):
    for d in scene[1]["runs"]["ce"]["mission"]["decisions"]:
        assert d["chosen"]["terms"]["ig_nav"] == d["chosen"]["terms"]["ig_search"] == 0


def test_transfer_size(scene):
    with open(path(scene[0]), "rb") as fh:
        size = len(gzip.compress(fh.read(), 6))
    assert size < MAX_TRANSFER, f"{scene[0]}: {size / 1e6:.2f} MB gzipped"
