"""N1 acceptance: 3-DOF guidance and fuel model."""

import math

import numpy as np
import pytest

from aircraft.guidance3dof import Guidance3DOF, State3, wrap
from config import Config, G0, DEG

DT = 0.1


def fly_steady_turn(g, phi, V, wind=(0.0, 0.0), seconds=600.0):
    s = State3(0.0, 0.0, V, 0.0, phi, 0.0)
    pts, t = [], 0.0
    for i in range(int(seconds / DT)):
        s, _ = g.step(s, phi, V, wind, DT)
        t += DT
        pts.append((t, s.x, s.y, s.V, s.phi))
    return np.array(pts)


def fit_circle(x, y):
    """Algebraic least-squares circle: radius."""
    A = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    c = np.linalg.lstsq(A, b, rcond=None)[0]
    cx, cy = c[0] / 2, c[1] / 2
    return math.sqrt(c[2] + cx * cx + cy * cy)


@pytest.mark.parametrize("phi_deg", [15, 30, 45])
def test_steady_turn_radius_in_still_air(phi_deg):
    g = Guidance3DOF()
    phi, V = phi_deg * DEG, g.cfg.airframe.v_cruise
    p = fly_steady_turn(g, phi, V)
    assert np.allclose(p[:, 3], V) and np.allclose(p[:, 4], phi)
    r = fit_circle(p[:, 1], p[:, 2])
    assert r == pytest.approx(V * V / (G0 * math.tan(phi)), rel=0.005)


def test_ground_track_is_the_air_circle_carried_by_the_wind():
    """Over the ground a turn in wind is a trochoid: subtract w t and the
    air-relative circle comes back with the same radius."""
    g = Guidance3DOF()
    phi, V, w = 30 * DEG, g.cfg.airframe.v_cruise, np.array([18.0, -7.0])
    p = fly_steady_turn(g, phi, V, wind=w)
    raw = fit_circle(p[:, 1], p[:, 2])
    x = p[:, 1] - w[0] * p[:, 0]
    y = p[:, 2] - w[1] * p[:, 0]
    r_air = V * V / (G0 * math.tan(phi))
    assert fit_circle(x, y) == pytest.approx(r_air, rel=0.005)
    assert abs(raw - r_air) / r_air > 0.05     # the raw track is not that circle


def test_wind_triangle_closes():
    g = Guidance3DOF()
    rng = np.random.default_rng(1)
    s = State3(0.0, 0.0, 100.0, 0.4, 0.2, 0.0)
    for _ in range(200):
        w = rng.normal(0, 10, 2)
        new, info = g.step(s, rng.uniform(-0.5, 0.5), rng.uniform(80, 120), w, DT)
        air = s.V * np.array([math.cos(s.psi), math.sin(s.psi)])
        assert np.allclose(info["ground_velocity"], air + w, atol=1e-12)
        assert np.allclose([(new.x - s.x) / DT, (new.y - s.y) / DT],
                           info["ground_velocity"], atol=1e-9)
        s = new


def test_fuel_flow_rises_with_airspeed_above_minimum_power_speed():
    g = Guidance3DOF()
    m = g.cfg.airframe.mass_mtow - 900.0
    q_vmp = (2 * m * G0 / (g.rho * g.S)) ** 0.5 * (g.k_ind / (3 * g.cdp)) ** 0.25
    vs = np.linspace(max(q_vmp, g.v_min(0.0, m)), g.cfg.airframe.v_max_tas, 40)
    ff = [g.fuel_flow(v, 0.0, m) for v in vs]
    assert np.all(np.diff(ff) > 0)
    # and below the minimum-power speed it falls with airspeed (polar shape)
    low = np.linspace(0.6 * q_vmp, 0.95 * q_vmp, 10)
    assert np.all(np.diff([g.power_required(v, 0.0, m) for v in low]) < 0)


def test_fuel_flow_rises_with_bank():
    g = Guidance3DOF()
    m, V = g.cfg.airframe.mass_mtow - 900.0, g.cfg.airframe.v_cruise
    ff = [g.fuel_flow(V, phi * DEG, m) for phi in range(0, 50, 5)]
    assert np.all(np.diff(ff) > 0)


def test_commands_are_clipped_to_limits_and_stall_margin():
    g = Guidance3DOF()
    s = State3(0.0, 0.0, 70.0, 0.0, 0.0, 0.0)
    phi_c, V_c = g.clip_commands(s, 80 * DEG, 10.0)
    assert phi_c == pytest.approx(g.cfg.limits.bank_max)
    assert V_c == pytest.approx(g.v_min(phi_c, g.mass(s)))
    _, V_c = g.clip_commands(s, 0.0, 500.0)
    assert V_c == pytest.approx(g.cfg.airframe.v_max_tas)


def test_fuel_burned_matches_integrated_flow_and_lightens_the_aircraft():
    g = Guidance3DOF()
    V = g.cfg.airframe.v_cruise
    s = State3(0.0, 0.0, V, 0.0, 0.0, 0.0)
    expected = 0.0
    for _ in range(3000):
        expected += g.fuel_flow(s.V, s.phi, g.mass(s)) * DT
        s, _ = g.step(s, 0.0, V, (0.0, 0.0), DT)
    assert s.fuel_burned == pytest.approx(expected, rel=1e-12)
    assert g.mass(s) < g.cfg.airframe.mass_mtow
