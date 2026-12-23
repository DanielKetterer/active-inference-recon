"""Ruling bg: hold tactical height changes to the live N7 model (sec. 3.5)."""

import math

import numpy as np
import pytest

from aircraft.autopilot import Autopilot, fly
from aircraft.dynamics6dof import Dynamics6DOF, IDX
from aircraft.guidance3dof import Guidance3DOF, State3
from aircraft.guidance_height import GuidanceWithHeight, HeightState, InfeasibleFlight
from config import Config, G0, isa_density


def test_level_flight_is_exactly_n1_including_wind_turns_and_fuel():
    g = GuidanceWithHeight()
    flat = Guidance3DOF(g.cfg)
    h = g.cfg.atmosphere.altitude
    s = HeightState(0, 0, g.cfg.airframe.v_cruise, 3.1, 0, h=h)
    f = State3(0, 0, s.V, s.psi, 0)
    for bank, speed in [(0.5, 105), (-0.4, 100), (0, 102)]:
        for _ in range(100):
            cmd = (bank, speed, (3, -7), g.cfg.sim.dt_3dof)
            s, _ = g.step(s, *cmd, h_c=h)
            f, _ = flat.step(f, *cmd)
            np.testing.assert_array_equal(s.as_array()[:6], f.as_array())
            assert s.h == h and s.gamma == 0


@pytest.mark.parametrize("burned", [0, 1700])  # stall margin, then structural limit
def test_banked_climb_uses_projected_speed_actual_load_and_available_power(burned):
    g = GuidanceWithHeight()
    cfg = g.cfg
    s = HeightState(0, 0, 100, 0, 0.4, burned, h=cfg.atmosphere.altitude + 100, gamma=0.15, dn=2)
    dt, m = cfg.sim.dt_3dof, g.mass(s)
    t, info = g.step(s, s.phi, 120, (5, -2), dt, h_c=s.h + 100)
    rho = isa_density(cfg, s.h)
    qS = rho * s.V ** 2 * g.S / 2
    cl = cfg.aero.C_L_max / cfg.limits.stall_margin ** 2
    n = min(cfg.limits.load_factor_max, qS * cl / (m * G0))
    assert info["n"] == pytest.approx(n)
    assert t.x == pytest.approx(dt * (s.V * math.cos(s.gamma) + 5))
    assert t.y == pytest.approx(-2 * dt)
    assert t.h - s.h == pytest.approx(dt * s.V * math.sin(s.gamma))
    assert t.psi == pytest.approx(dt * G0 * n * math.sin(s.phi) / (s.V * math.cos(s.gamma)))
    assert t.gamma - s.gamma == pytest.approx(dt * G0 * (n * math.cos(s.phi) - math.cos(s.gamma)) / s.V)
    pr = cfg.propulsion
    power = cfg.airframe.power_max * (rho / cfg.atmosphere.rho_0) ** pr.lapse_exponent * pr.eta_prop
    drag = qS * (g.cdp + g.k_ind * (n * m * G0 / qS) ** 2)
    assert t.V - s.V == pytest.approx(dt * ((power / s.V - drag) / m - G0 * math.sin(s.gamma)))
    assert t.fuel_burned - burned == pytest.approx(dt * power * pr.bsfc / pr.eta_prop)


def test_rejects_unsafe_entry_and_overspeed_exit():
    g = GuidanceWithHeight()
    h, vmax = g.cfg.atmosphere.altitude, g.cfg.airframe.v_max_tas
    slow = HeightState(0, 0, 75, 0, 0.5, h=h)
    with pytest.raises(InfeasibleFlight, match="v_min"):
        g.step(slow, 0, 100, (0, 0), 0.1, h_c=h)
    dive = HeightState(0, 0, vmax, 0, 0, h=h, gamma=-0.1)
    with pytest.raises(InfeasibleFlight, match="v_max_tas"):
        g.step(dive, 0, vmax, (0, 0), 0.1, h_c=h - 200)


@pytest.fixture(scope="module")
def flights():
    """Fly the four sec. 3.5 maneuvers at each mass in one 6-DOF batch."""
    cfg = Config()
    af, tac = cfg.airframe, cfg.tactical
    h0, V = cfg.atmosphere.altitude, af.v_cruise
    light = af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity
    masses = np.repeat([light, af.mass_mtow], 4)
    model = Dynamics6DOF(cfg)
    x0 = np.vstack([model.trim_level(V, m, h0)["x"] for m in masses])
    model.mass0 = masses

    def targets(t):
        step = tac.climb_step
        return h0 + np.tile([tac.sep_vertical, step, -step, step * (1 + int(t // tac.segment))], 2)

    def command(t, x, aux):
        return dict(phi=0.0, V=V, h=targets(t))

    dt = cfg.sim.dt_3dof
    _, hist = fly(model, Autopilot(model), x0, command, tac.horizon * tac.segment,
                  every=round(dt / cfg.sim.dt_6dof))
    g = GuidanceWithHeight(cfg)
    runs = []
    for i, mass in enumerate(masses):
        s = HeightState(0, 0, V, 0, 0, af.mass_mtow - mass, h=h0)
        states = [s]
        for t in hist["t"][:-1]:
            try:
                s, info = g.step(s, 0, V, (0, 0), dt, h_c=targets(t)[i])
            except InfeasibleFlight as exc:
                assert "v_min" in str(exc)
                break
            assert 0 <= info["throttle"] <= 1 + 1e-12
            assert 0 <= info["n"] <= cfg.limits.load_factor_max
            assert s.V >= g.minimum_speed(s)
            states.append(s)
        runs.append(states)
    return g, hist, runs


@pytest.mark.parametrize("i", [0, 1, 2, 4, 5, 6])
def test_height_and_airspeed_follow_6dof_over_the_whole_horizon(flights, i):
    g, hist, runs = flights
    h0, tac = g.cfg.atmosphere.altitude, g.cfg.tactical
    z = np.array([s.h - h0 for s in runs[i]])
    ref = -hist["x"][:, i, 2] - h0
    assert len(z) == len(ref)
    assert np.max(np.abs(z - ref)) < 6.0
    assert np.max(np.abs([s.V for s in runs[i]] - hist["Va"][:, i])) < 1.0

    def crossing(dh):
        return hist["t"][np.flatnonzero(np.abs(dh) >= tac.sep_vertical)[0]]

    # A target exactly on the threshold crosses late, at low vertical speed.
    if i % 4 == 0:
        assert crossing(z) > tac.segment
        assert abs(crossing(z) - crossing(ref)) <= 1.5
    else:
        assert crossing(z) < tac.segment
        assert abs(crossing(z) - crossing(ref)) <= 0.3


@pytest.mark.parametrize("i", [3, 7])
def test_stacked_climbs_refused_near_the_6dof_margin_crossing(flights, i):
    g, hist, runs = flights
    x = hist["x"][:, i]
    burned = runs[i][0].fuel_burned
    reference = (HeightState(0, 0, v, 0, 0, burned + row[IDX["fuel"]], h=-row[2])
                 for v, row in zip(hist["Va"][:, i], x))
    first = next(k for k, s in enumerate(reference) if s.V < g.minimum_speed(s))
    rejected = len(runs[i])
    assert rejected < len(hist["t"])
    assert abs(hist["t"][rejected] - hist["t"][first]) <= 1.5
