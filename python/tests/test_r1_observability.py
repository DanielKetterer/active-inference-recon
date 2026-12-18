"""R1: the observability claims in mathematical_model.md sec. 4.3.

Each test can fail: a different measurement model (for example flow in the
world frame, or a heading reference in the flow sensor) breaks them.
"""

import numpy as np
import pytest

from analysis.observability import (observability_matrix, rank, null_directions,
                                    rotation_direction, h_flow, jacobian)

CAL = slice(2, 6)   # w_x, w_y, b, k


def state(wind, wdir=0.3):
    return np.array([100.0, -50.0, wind * np.cos(wdir), wind * np.sin(wdir),
                     np.radians(2.0), 0.03])


@pytest.mark.parametrize("sensor", ["flow", "gps_vel"])
@pytest.mark.parametrize("wind", [0.0, 8.0, 25.0])
def test_straight_flight_leaves_two_calibration_directions_unseen(sensor, wind):
    r, _ = rank(observability_matrix(sensor, state(wind), "straight")[:, CAL])
    assert r == 2


@pytest.mark.parametrize("wind", [0.0, 8.0, 25.0])
def test_orbit_with_gps_velocity_observes_wind_bias_and_scale(wind):
    r, _ = rank(observability_matrix("gps_vel", state(wind), "orbit")[:, CAL])
    assert r == 4


@pytest.mark.parametrize("wind", [0.0, 8.0, 25.0])
def test_orbit_with_flow_only_never_observes_heading_bias(wind):
    O = observability_matrix("flow", state(wind), "orbit")[:, CAL]
    r, _ = rank(O)
    assert r == 3
    null = null_directions(O)
    assert null.shape[0] == 1
    expected = rotation_direction(state(wind))[CAL]
    expected /= np.linalg.norm(expected)
    assert abs(abs(null[0] @ expected) - 1.0) < 1e-6


def test_flow_is_invariant_under_joint_rotation_of_wind_and_bias():
    """The exact statement behind the rank deficit, for a finite rotation."""
    s = state(15.0)
    d = 0.04
    t = s.copy()
    c, sn = np.cos(-d), np.sin(-d)
    t[2], t[3] = c * s[2] - sn * s[3], sn * s[2] + c * s[3]
    t[4] = s[4] + d
    for psi in np.linspace(-np.pi, np.pi, 13):
        assert np.allclose(h_flow(s, psi, 103.0), h_flow(t, psi, 103.0), atol=1e-9)


@pytest.mark.parametrize("wind", [0.0, 15.0])
def test_position_fixes_through_a_turn_observe_everything(wind):
    r, _ = rank(observability_matrix("pos", state(wind), "orbit"))
    assert r == 6


@pytest.mark.parametrize("wind", [0.0, 15.0])
def test_position_fixes_in_straight_flight_cannot_split_bias_from_crosswind(wind):
    r, _ = rank(observability_matrix("pos", state(wind), "straight"))
    assert r == 4


def test_bias_moves_the_dead_reckoned_track():
    """Unobservable to flow is not harmless: a heading bias error rotates the
    whole ground track, about V * db of cross-track drift per second."""
    from analysis.observability import ground_velocity
    s = state(0.0)
    J = jacobian(lambda z: ground_velocity(z, 0.0, 103.0), s)
    assert abs(J[1, 4]) == pytest.approx(103.0 / 1.03 * np.cos(s[4]), rel=1e-6)


@pytest.mark.parametrize("wind", [0.0, 15.0])
def test_gps_and_flow_together_see_heading_bias_in_straight_flight(wind):
    """Found in N2: GPS sees the ground velocity in the world frame and flow
    sees it in the body frame, so together they fix b without turning. What
    stays hidden in straight flight is airspeed scale against along-track
    wind (one direction)."""
    s = state(wind)
    O = np.vstack([observability_matrix("flow", s, "straight"),
                   observability_matrix("gps_vel", s, "straight")])[:, CAL]
    r, _ = rank(O)
    assert r == 3
    null = null_directions(O)[0]
    assert abs(null[2]) < 1e-6                     # b is not in the hidden direction
    assert abs(null[3]) > 0.005                    # k is (0.01 of k per 1 m/s of wind)
