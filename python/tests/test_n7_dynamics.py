"""N7 acceptance tests 1 to 4 and the MTOW finding (spec, Milestones: N7;
rulings an to au in mathematical_model.md sec. 11).

Each test was run against a broken variant before it was accepted; the
variants are listed in milestone_notes.md (N7)."""

import math

import numpy as np
import pytest

from config import Config, derived, blended_lift, DEG, G0
from aircraft.dynamics6dof import (Dynamics6DOF, SaturationLog, IDX, euler,
                                   rot_body_to_ned, quat_from_euler, to_world)
from aircraft.autopilot import Autopilot, fly, from_3dof
from aircraft.guidance3dof import Guidance3DOF


def closure_mass(cfg):
    af = cfg.airframe
    return af.mass_mtow - cfg.propulsion.closure_mass_fraction * af.fuel_capacity


# ------------------------------------------------------------ model basics
def test_rotation_and_euler_round_trip():
    phi, th, psi = 0.3, -0.2, 2.5
    e = quat_from_euler(np.array([phi]), np.array([th]), np.array([psi]))
    p2, t2, s2 = euler(e)
    assert (p2[0], t2[0], s2[0]) == pytest.approx((phi, th, psi), abs=1e-12)
    R = rot_body_to_ned(e)[0]
    assert R @ R.T == pytest.approx(np.eye(3), abs=1e-12)
    # body x points along the heading, pitched up by theta
    assert R[:, 0] == pytest.approx([math.cos(th) * math.cos(psi),
                                     math.cos(th) * math.sin(psi), -math.sin(th)], abs=1e-12)


def test_world_frame_conversion_matches_config_convention():
    m = Dynamics6DOF()
    x = m.state(1, Va=100.0, psi_ned=0.0, pn=10.0, pe=20.0)   # flying north
    xe, yn, h, psi = to_world(x)
    assert (xe[0], yn[0]) == (20.0, 10.0)
    assert psi[0] == pytest.approx(math.pi / 2)              # north is +90 deg from east
    assert h[0] == pytest.approx(Config().atmosphere.altitude)


def test_stall_blend_peaks_at_cl_max():
    """Ruling ao: the 6-DOF lift tops out where the 3-DOF stall speed says."""
    cfg = Config()
    a0 = derived(cfg)["stall_alpha0"][0]
    a = np.linspace(0, 0.5, 50001)
    cl, _ = blended_lift(cfg.aero, a, a0)
    assert cl.max() == pytest.approx(cfg.aero.C_L_max, abs=1e-6)
    # the Beard-McLain centre would have let lift pass C_L_max
    cl_bm, _ = blended_lift(cfg.aero, a, cfg.aero.stall_alpha0)
    assert cl_bm.max() > cfg.aero.C_L_max + 0.5


def test_thrust_power_counts_eta_once():
    """Ruling ap: at full throttle, T V_a equals the derived thrust power."""
    cfg = Config()
    m = Dynamics6DOF(cfg)
    x = m.state(1, Va=100.0, act=(0, 0, 0, 1.0))
    _, _, aux = m.forces_moments(x, np.zeros(3), np.zeros((1, 3)))
    assert aux["thrust"][0] * 100.0 == pytest.approx(derived(cfg)["power_available"][0],
                                                     rel=1e-9)
    assert aux["fuel_flow"][0] == pytest.approx(
        derived(cfg)["power_available"][0] / cfg.propulsion.eta_prop * cfg.propulsion.bsfc,
        rel=1e-9)


# ------------------------------------------------------------ test 1: trim
@pytest.mark.parametrize("which", ["closure", "mtow"])
def test_trim_exists_at_cruise_in_level_flight_with_surfaces_inside_limits(which):
    cfg = Config()
    m = Dynamics6DOF(cfg)
    mass = closure_mass(cfg) if which == "closure" else cfg.airframe.mass_mtow
    t = m.trim_level(cfg.airframe.v_cruise, mass)
    li = cfg.limits
    assert t["residual"] < 1e-9
    assert abs(t["de"]) < li.elevator_max
    assert 0.0 < t["thr"] < 1.0
    assert t["alpha"] < derived(cfg)["stall_alpha0"][0] - 5 * DEG
    # the trim is a trim of the integrated model too: 20 s open loop barely moves
    m.mass0 = mass
    x = t["x"].copy()
    for _ in range(2000):
        x, _ = m.step(x, t["x"][:, IDX["act"]], np.zeros(3), np.zeros((1, 3)), 0.01)
    assert abs(-x[0, 2] - cfg.atmosphere.altitude) < 1.0
    assert np.linalg.norm(x[0, 3:6]) == pytest.approx(cfg.airframe.v_cruise, abs=0.05)


def test_level_trim_fuel_flow_equals_the_3dof_fuel_model():
    """Ruling an: same polar, so level trim at the same mass burns the same fuel."""
    cfg = Config()
    m, g3 = Dynamics6DOF(cfg), Guidance3DOF(cfg)
    for mass in (closure_mass(cfg), cfg.airframe.mass_mtow):
        t = m.trim_level(cfg.airframe.v_cruise, mass)
        m.mass0 = mass
        _, _, aux = m.forces_moments(t["x"], np.zeros(3), np.zeros((1, 3)))
        assert aux["fuel_flow"][0] == pytest.approx(
            g3.fuel_flow(cfg.airframe.v_cruise, 0.0, mass), rel=2e-3)


# ------------------------------------------------------ test 2: agreement
@pytest.fixture(scope="module")
def steady_turns():
    """Four steady coordinated turns flown together: closure mass and MTOW,
    30 and 45 deg, cruise speed, still air, the autopilot holding bank,
    altitude and airspeed. Measured from 100 s to 200 s."""
    cfg = Config()
    m = Dynamics6DOF(cfg)
    mc, mt = closure_mass(cfg), cfg.airframe.mass_mtow
    masses = np.array([mc, mc, mt, mt])
    banks = np.array([30, 45, 30, 45]) * DEG
    V = cfg.airframe.v_cruise
    x0 = np.vstack([m.trim_level(V, mm)["x"] for mm in masses])
    m.mass0 = masses
    ap = Autopilot(m)
    h0 = cfg.atmosphere.altitude
    x, H = fly(m, ap, x0, lambda t, x, a: {"phi": banks, "h": h0, "V": V}, 200.0, every=10)
    return cfg, masses, banks, H


def _turn_measures(H, i, t_from=100.0):
    t = H["t"]
    w = t >= t_from
    pn, pe = H["x"][w, i, 0], H["x"][w, i, 1]
    A = np.c_[2 * pn, 2 * pe, np.ones(w.sum())]
    c = np.linalg.lstsq(A, pn ** 2 + pe ** 2, rcond=None)[0]
    radius = math.sqrt(c[2] + c[0] ** 2 + c[1] ** 2)
    course = np.unwrap(np.arctan2(np.gradient(pe, t[w]), np.gradient(pn, t[w])))
    rate = abs(np.polyfit(t[w], course, 1)[0])
    return radius, rate, H["fuel_flow"][w, i].mean(), H["x"][w, i, 17].mean()


@pytest.mark.parametrize("i", range(4))
def test_steady_coordinated_turn_matches_3dof_radius_rate_and_fuel(steady_turns, i):
    cfg, masses, banks, H = steady_turns
    g3 = Guidance3DOF(cfg)
    V = cfg.airframe.v_cruise
    radius, rate, ff, burned = _turn_measures(H, i)
    assert radius == pytest.approx(g3.turn_radius(V, banks[i]), rel=0.02)
    assert rate == pytest.approx(G0 * math.tan(banks[i]) / V, rel=0.02)
    assert ff == pytest.approx(g3.fuel_flow(V, banks[i], masses[i] - burned), rel=0.05)


def test_steady_turns_are_steady(steady_turns):
    """The agreement is measured on a settled turn, not a transient."""
    cfg, masses, banks, H = steady_turns
    w = H["t"] >= 100.0
    h_err = -H["x"][w, :, 2] - cfg.atmosphere.altitude
    assert np.abs(h_err).max() < 1.0
    assert np.abs(H["Va"][w] - cfg.airframe.v_cruise).max() < 0.2
    assert np.abs(H["phi"][w] - banks).max() < 0.1 * DEG
    assert np.abs(H["beta"][w]).max() < 0.1 * DEG


def test_3dof_and_6dof_fly_the_same_track_on_the_same_command():
    """The boundary between the levels: one 3-DOF command sequence (a 30 deg
    turn one way, then the other, then wings level), in a 15 m/s crosswind,
    flown by both models from the same start. Bank sign, heading and wind
    conventions must all agree for the ground tracks to meet."""
    cfg = Config()
    mass = closure_mass(cfg)
    V, h0 = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    wind_w = np.array([15.0, 0.0])                       # world frame: from the west

    def phi_cmd(t):
        return 30 * DEG if t < 40 else (-30 * DEG if t < 80 else 0.0)

    m = Dynamics6DOF(cfg)
    m.mass0 = mass
    x0 = m.trim_level(V, mass)["x"]                       # heading north
    ap = Autopilot(m)
    from aircraft.dynamics6dof import wind_world_to_ned
    w_ned = wind_world_to_ned(wind_w)[0]
    x0[:, 3:6] += (rot_body_to_ned(x0[:, IDX["quat"]])[0].T @ w_ned)   # start in the air mass
    _, H = fly(m, ap, x0, lambda t, x, a: from_3dof(phi_cmd(t), V, h0), 120.0,
               wind_ned=w_ned, every=100)
    xe, yn, _, _ = to_world(H["x"][-1])
    g3 = Guidance3DOF(cfg)
    from aircraft.guidance3dof import State3
    s3 = State3(x=0.0, y=0.0, V=V, psi=math.pi / 2, phi=0.0)
    for k in range(1200):
        s3, _ = g3.step(s3, phi_cmd(k * 0.1), V, wind_w, 0.1)
    # 12.3 km flown. A sign or frame error mirrors a leg and misses by km; the
    # models legitimately differ by roll-in time at each reversal (3-DOF bank
    # lag tau_phi = 1 s) and the 1% turn-rate deficit (milestone notes, N7):
    # about 220 m. Tolerance 3% of the distance flown.
    assert math.hypot(xe[0] - s3.x, yn[0] - s3.y) < 0.03 * V * 120.0
    assert math.hypot(s3.x, s3.y) > 8000.0


# ------------------------------------------------------ test 3: saturation
def test_rate_and_position_saturation_are_detected_and_logged():
    cfg = Config()
    m = Dynamics6DOF(cfg)
    t = m.trim_level(cfg.airframe.v_cruise, closure_mass(cfg))
    x = np.repeat(t["x"], 3, axis=0)
    base = x[:, IDX["act"]].copy()
    cmd = base.copy()
    cmd[1, 1] = base[1, 1] + 15 * DEG            # elevator step: rate-limited only
    cmd[2, 1] = 40 * DEG                         # beyond the elevator limit
    log = SaturationLog(3)
    for k in range(100):
        x, _ = m.step(x, cmd, np.zeros(3), np.zeros((3, 3)), 0.01, t=k * 0.01, log=log)
    assert not log.any()[0]
    assert log.rate_time[1, 1] > 0 and log.pos_time[1, 1] == 0
    assert log.first_rate[1, 1] == 0.0
    assert log.pos_time[2, 1] == pytest.approx(1.0, abs=0.011)
    assert x[2, 14] == pytest.approx(cfg.limits.elevator_max, abs=1e-5)   # servo approach
    # rate limit: 15 deg at 60 deg/s takes at least 0.25 s
    assert log.rate_time[1, 1] >= 0.2


def test_a_break_turn_saturates_the_aileron_and_a_gentle_bank_does_not():
    """A 3 deg bank step asks the aileron for about 29 deg/s (limit 60). A
    10 deg step already rate-limits it for 0.04 s, which the log reports."""
    cfg = Config()
    m = Dynamics6DOF(cfg)
    mass = closure_mass(cfg)
    m.mass0 = mass
    x0 = np.repeat(m.trim_level(cfg.airframe.v_cruise, mass)["x"], 2, axis=0)
    ap = Autopilot(m)
    h0, V = cfg.atmosphere.altitude, cfg.airframe.v_cruise
    banks = np.array([60.0, 3.0]) * DEG
    log = SaturationLog(2)
    fly(m, ap, x0, lambda t, x, a: {"phi": banks, "h": h0, "V": V}, 10.0, log=log,
        every=10 ** 9)
    s = log.summary(0)
    assert s["aileron"]["position_s"] > 0.1
    assert s["aileron"]["first_position_t"] < 0.05
    assert not log.any()[1]


# ------------------------------------------------------ test 4: energy
def _glide(dt):
    cfg = Config()
    cfg.sim.dt_6dof = dt
    mass = closure_mass(cfg)
    ref = Dynamics6DOF(cfg)
    ref.mass0 = mass
    ap = Autopilot(ref)
    m = Dynamics6DOF(cfg, drag=False, side_force=False)
    m.mass0 = mass
    ap.m = m
    x0 = m.trim_level(cfg.airframe.v_cruise, mass)["x"]
    x0[:, 16] = 0.0
    cmd = lambda t, x, a: {"phi": 25 * DEG if t < 20 else -25 * DEG, "theta": -3 * DEG,
                           "throttle": 0.0}
    _, H = fly(m, ap, x0, cmd, 60.0, dt=dt)
    E = np.array([m.energy(X)[0] for X in H["x"]])
    return np.abs(E / E[0] - 1).max(), H


def test_energy_is_conserved_in_a_zero_drag_glide():
    """With no drag, no side force and no thrust, lift is perpendicular to the
    air-relative velocity, which in still air is the inertial velocity, so the
    CG's kinetic plus potential energy is constant whatever the attitude does.
    The glide banks both ways and trades about 480 m for speed."""
    err, H = _glide(0.01)
    assert -H["x"][-1, 0, 2] < -H["x"][0, 0, 2] - 300.0       # it really descended
    assert err < 1e-8


def test_integration_error_is_fourth_order():
    """RK4: halving the step cuts the energy error by about 16."""
    e1, _ = _glide(0.01)
    e2, _ = _glide(0.02)
    assert e2 / e1 > 8.0


def test_torque_free_rotation_conserves_energy_and_angular_momentum():
    """The rotational equations, with the product of inertia Jxz, checked on
    their own: no forces, no moments, a tumbling body."""
    m = Dynamics6DOF()
    x = m.state(1, Va=0.0, rates=(0.8, -0.5, 0.6), act=(0, 0, 0, 0))

    def no_air(x, wind, gust):
        n = len(x)
        aux = dict(R=rot_body_to_ned(x[:, IDX["quat"]]), mass=np.full(n, 1000.0),
                   fuel_flow=np.zeros(n))
        return np.zeros((n, 3)), np.zeros((n, 3)), aux

    m.forces_moments = no_air
    E0, H0 = m.rotational_energy(x)[0], m.angular_momentum_ned(x)[0]
    for _ in range(2000):
        x, _ = m.step(x, x[:, IDX["act"]], np.zeros(3), np.zeros((1, 3)), 0.005)
    assert m.rotational_energy(x)[0] == pytest.approx(E0, rel=1e-9)
    assert m.angular_momentum_ned(x)[0] == pytest.approx(H0, rel=1e-8, abs=1e-6)


def test_body_rate_response_to_moments_equals_inverse_inertia():
    """The moment terms of the rotational equations (the Gamma constants,
    including the Jxz roll-yaw coupling) against J^-1 M computed directly."""
    m = Dynamics6DOF()
    Jx, Jy, Jz, Jxz = m.J
    J = np.array([[Jx, 0, -Jxz], [0, Jy, 0], [-Jxz, 0, Jz]])
    x = m.state(1, Va=0.0, act=(0, 0, 0, 0))
    rng = np.random.default_rng(0)
    for _ in range(3):
        M = rng.normal(size=3) * 1e4

        def moment_only(x, wind, gust, M=M):
            aux = dict(R=rot_body_to_ned(x[:, IDX["quat"]]), mass=np.full(len(x), 1000.0),
                       fuel_flow=np.zeros(len(x)))
            return np.zeros((len(x), 3)), np.tile(M, (len(x), 1)), aux

        dx, _ = m.deriv(x, x[:, IDX["act"]], np.zeros(3), np.zeros((1, 3)),
                        fm=moment_only(x, None, None))
        assert dx[0, 10:13] == pytest.approx(np.linalg.solve(J, M), rel=1e-12)


# ------------------------------------------------------ the MTOW finding
def test_60_deg_level_turn_at_cruise_cannot_be_held_at_mtow_but_can_at_closure_mass():
    """R1 finding, now on the 6-DOF model (config test
    test_max_bank_turn_is_not_flyable_at_cruise_at_mtow). Commanded: 60 deg
    bank, full power, altitude hold, at cruise speed. The autopilot never
    exceeds the stall margin, so at MTOW the margin binds (2.0 g needed,
    about 1.9 g allowed) and the aircraft loses altitude. At closure mass the
    same command holds."""
    cfg = Config()
    m = Dynamics6DOF(cfg)
    V, h0 = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    masses = np.array([closure_mass(cfg), cfg.airframe.mass_mtow])
    x0 = np.vstack([m.trim_level(V, mm)["x"] for mm in masses])
    m.mass0 = masses
    ap = Autopilot(m)
    bound = np.zeros(2)
    cl_margin = cfg.aero.C_L_max / cfg.limits.stall_margin ** 2
    cl_max_seen = np.zeros(2)

    def cmd(t, x, aux):
        if t > 15.0:          # after the roll-in and the altitude loop's recovery
            bound[:] += ap.last_bound * 0.01
        if t > 0.0:
            cl_max_seen[:] = np.maximum(cl_max_seen, aux["CL"])
        return {"phi": 60 * DEG, "h": h0, "throttle": 1.0}

    _, H = fly(m, ap, x0, cmd, 30.0, every=100)
    loss = h0 - (-H["x"][:, :, 2]).min(axis=0)
    # MTOW: after the roll-in, the margin binds almost throughout (13 of 15 s;
    # the sink raises the speed and with it the margin) and height is lost
    assert loss[1] > 50.0 and bound[1] > 10.0
    assert loss[0] < 25.0 and bound[0] == 0.0          # closure: holds, margin free
    # the margin is respected (2% for gust-free transients of the n loop)
    assert (cl_max_seen < cl_margin * 1.02).all()
