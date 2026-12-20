"""N7 acceptance test 5: each emergency maneuver's precomputed funnel contains
at least 95% of fresh Monte Carlo trajectories under turbulence (spec,
Milestones: N7; ruling aq builds the repertoire in N7, ruling at builds the
funnels under moderate turbulence and checks coverage under light and calm).

Fresh runs use seeds the build never saw. The break turn at closure mass runs
in the fast suite; the other maneuvers, MTOW, and the light and calm checks
are marked slow (about 2 min)."""

import numpy as np
import pytest

from config import Config
from aircraft.dynamics6dof import Dynamics6DOF
from aircraft.autopilot import Autopilot
from aircraft.maneuvers import REPERTOIRE, build_funnel, fly_maneuver, command_fn

BUILD_SEED, FRESH_SEED = 101, 202


def _funnel_and_fresh(name, mass=None, intensity_fresh="moderate", runs=400):
    cfg = Config()
    f, _ = build_funnel(name, cfg=cfg, mass=mass, runs=runs, seed=BUILD_SEED)
    fresh = fly_maneuver(name, runs, cfg=cfg, mass=mass, intensity=intensity_fresh,
                         seed=FRESH_SEED)
    return f, fresh


@pytest.mark.parametrize("name", [n if n == "break_right" else
                                  pytest.param(n, marks=pytest.mark.slow) for n in REPERTOIRE])
def test_funnel_contains_95pct_of_fresh_runs_at_closure_mass(name):
    f, fresh = _funnel_and_fresh(name)
    assert f.intensity == "moderate"
    assert f.contains(fresh["track"]).mean() >= 0.95


@pytest.mark.slow
@pytest.mark.parametrize("name", REPERTOIRE)
def test_funnel_contains_95pct_of_fresh_runs_at_mtow(name):
    f, fresh = _funnel_and_fresh(name, mass=Config().airframe.mass_mtow)
    assert f.contains(fresh["track"]).mean() >= 0.95


@pytest.mark.slow
@pytest.mark.parametrize("name", REPERTOIRE)
@pytest.mark.parametrize("intensity", ["light", "calm"])
def test_moderate_funnel_contains_light_and_calm_runs(name, intensity):
    cfg = Config()
    f, _ = build_funnel(name, cfg=cfg, runs=400, seed=BUILD_SEED)
    fresh = fly_maneuver(name, 200, cfg=cfg, intensity=intensity, seed=FRESH_SEED)
    assert f.contains(fresh["track"]).mean() >= 0.95


def test_a_calm_funnel_does_not_contain_turbulent_runs():
    """The containment test can fail: a funnel built without turbulence is
    far too narrow for moderate turbulence."""
    cfg = Config()
    f, _ = build_funnel("break_right", cfg=cfg, runs=100, seed=BUILD_SEED,
                        intensity="calm")
    fresh = fly_maneuver("break_right", 100, cfg=cfg, intensity="moderate",
                         seed=FRESH_SEED)
    assert f.contains(fresh["track"]).mean() < 0.5


def test_a_closure_mass_funnel_does_not_cover_the_mtow_break_turn():
    """Funnels depend on mass (model sec. 3.4): at MTOW the break turn sinks
    under the stall margin, outside a funnel built at closure mass."""
    cfg = Config()
    f, _ = build_funnel("break_right", cfg=cfg, runs=200, seed=BUILD_SEED)
    fresh = fly_maneuver("break_right", 100, cfg=cfg, mass=cfg.airframe.mass_mtow,
                         seed=FRESH_SEED)
    assert f.contains(fresh["track"]).mean() < 0.5


def test_maneuvers_do_what_their_names_say():
    """Calm air, closure mass, after funnel_T: direction and sign of each."""
    cfg = Config()
    end = {}
    for name in REPERTOIRE:
        out = fly_maneuver(name, 1, cfg=cfg, intensity="calm", seed=0)
        end[name] = out["track"][-1, 0]
    assert abs(end["continue"][1]) < 5 and abs(end["continue"][2]) < 5
    assert end["break_right"][1] > 300 and end["break_left"][1] < -300
    assert end["break_right"][1] == pytest.approx(-end["break_left"][1], rel=0.02)
    assert end["pull_up"][2] > 150
    assert end["shear_escape"][2] > 100
    assert end["descend"][2] < -100
    assert end["pull_up"][2] > end["shear_escape"][2]


def test_break_bank_respects_the_stall_margin_at_mtow():
    """Ruling aq: the break turn banks only as far as the margin allows."""
    cfg = Config()
    out = fly_maneuver("break_right", 1, cfg=cfg, mass=cfg.airframe.mass_mtow,
                       intensity="calm", seed=0, T=2.0)
    a0 = cfg.aero.C_L_max / cfg.limits.stall_margin ** 2
    H = out["hist"]
    qS = 0.5 * Dynamics6DOF(cfg).rho(cfg.atmosphere.altitude) * H["Va"][:, 0] ** 2 \
        * Dynamics6DOF(cfg).S
    CL_needed = H["n_z"][:, 0] * cfg.airframe.mass_mtow * 9.80665 / qS
    assert CL_needed.max() <= a0 * 1.03
