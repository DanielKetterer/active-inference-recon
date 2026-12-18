"""R1: config provenance and the aircraft closure (mathematical_model.md sec. 3)."""

import math
from dataclasses import fields

import pytest

from config import (Config, SOURCES, derived, isa_density, turbulence_sigma,
                    G0, FT, LB, KT)


def test_every_parameter_has_exactly_one_provenance():
    cfg = Config()
    for gf in fields(cfg):
        for f in fields(getattr(cfg, gf.name)):
            m = f.metadata
            assert m.get("kind") in ("public", "setting", "assumed"), f.name
            if m["kind"] == "public":
                assert m["source"] in SOURCES, f.name
            if m["kind"] == "assumed":
                lo, hi = m["range"]
                v = getattr(getattr(cfg, gf.name), f.name)
                assert lo <= v <= hi, f"{gf.name}.{f.name}={v} outside {m['range']}"


def test_public_unit_conversions():
    af = Config().airframe
    assert af.fuel_capacity == pytest.approx(1814.4, abs=0.1)
    assert af.v_max_tas == pytest.approx(123.47, abs=0.01)
    assert af.v_cruise == pytest.approx(102.82, abs=0.01)
    assert af.power_max == pytest.approx(671.1e3, rel=1e-3)


def test_isa_density_matches_standard_table():
    cfg = Config()
    assert isa_density(cfg, 0.0) == pytest.approx(1.225, rel=1e-6)
    assert isa_density(cfg, 6096.0) == pytest.approx(0.6527, rel=2e-3)


def test_turbulence_table_reproduces_its_own_points():
    cfg = Config()
    assert turbulence_sigma(cfg, "light", 15000 * FT) == pytest.approx(4.6 * FT)
    assert turbulence_sigma(cfg, "moderate", 25000 * FT) == pytest.approx(6.6 * FT)


def test_closure_is_physical():
    d = derived()
    assert 0.010 < d["C_D_p"][0] < 0.035
    assert 0.3 < d["power_cruise_fraction"][0] < 0.9
    assert 12 < d["L_over_D_cruise"][0] < 30


def test_aerosonde_drag_cannot_reach_public_max_speed():
    """The reason C_D_p is derived rather than copied (sec. 3.2)."""
    cfg = Config()
    d = derived(cfg)
    rho, S, k = d["rho"][0], d["wing_area"][0], d["k_induced"][0]
    af = cfg.airframe
    m = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity
    q = 0.5 * rho * af.v_max_tas ** 2
    cl = m * G0 / (q * S)
    p_req = q * S * af.v_max_tas * (cfg.aero.C_D_p_aerosonde + k * cl * cl)
    assert p_req > 1.5 * d["power_available"][0]


def test_cruise_and_steep_turns_clear_stall_with_margin():
    cfg = Config()
    d = derived(cfg)
    vs = d["v_stall_mtow"][0]
    for phi in (cfg.limits.bank_steep, cfg.mission.orbit_bank):
        vs_turn = vs / math.sqrt(math.cos(phi))
        assert cfg.airframe.v_cruise > cfg.limits.stall_margin * vs_turn


def test_max_bank_turn_is_not_flyable_at_cruise_at_mtow():
    """A finding the reflex level must respect: at MTOW and mission altitude,
    a 60 deg break turn at cruise speed is within stall margin only if mass
    has come down. N7 checks this on the 6-DOF model."""
    cfg = Config()
    d = derived(cfg)
    vs_turn = d["v_stall_mtow"][0] / math.sqrt(math.cos(cfg.limits.bank_max))
    assert cfg.airframe.v_cruise < cfg.limits.stall_margin * vs_turn


def test_orbit_bank_matches_the_specs_one_minute_orbit():
    d = derived()
    assert 55 < d["turn_period_orbit"][0] < 75
