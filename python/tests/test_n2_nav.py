"""N2 acceptance: the navigation filter (mathematical_model.md sec. 4.3, 5.1),
with the R1 amendments (sec. 11 a)."""

import math

import numpy as np
import pytest
from scipy.stats import chi2

from analysis.observability import jacobian
from config import Config, DEG
from estimation import nav_ekf as ne
from sim.flight import fly, nees
from world.scenario import generate
from world.zones import Landmark

CAL = [2, 3, 4, 5]                        # w_x, w_y, b, k


# ---------------------------------------------------------------- algebra
@pytest.mark.parametrize("kind", ["gps_pos", "gps_vel", "flow", "landmark"])
def test_measurement_jacobians_match_central_differences(kind):
    h, H = ne.MODELS[kind]
    rng = np.random.default_rng(0)
    for _ in range(20):
        m = np.r_[rng.normal(0, 1e4, 2), rng.normal(0, 10, 2), rng.normal(0, 0.05),
                  rng.normal(0, 0.03), rng.normal(0, 1, 2)]
        V, psi = rng.uniform(80, 120), rng.uniform(-np.pi, np.pi)
        assert np.abs(jacobian(lambda z: h(z, V, psi), m) - H(m, V, psi)).max() < 1e-6


def test_prediction_jacobian_matches_central_differences():
    p = ne.NavParams.from_config()
    m = np.array([100.0, 200.0, 8.0, -5.0, 0.03, 0.02, 0.5, -0.3])
    Jn = jacobian(lambda z: ne.predict(z, np.zeros((ne.N, ne.N)), 101.0, 0.7, 0.5, 5, p)[0], m)
    P1 = ne.predict(m, np.eye(ne.N), 101.0, 0.7, 0.5, 5, p)[1]
    Q = ne.predict(m, np.zeros((ne.N, ne.N)), 101.0, 0.7, 0.5, 5, p)[1]
    assert np.abs((P1 - Q) - Jn @ Jn.T).max() < 1e-5


def test_linearizing_at_the_noisy_sample_biases_the_scale_estimate():
    """The N2 finding behind update(V_lin, psi_lin): with the Jacobian taken
    at the same noisy air-data sample that sits in the innovation, k drifts
    steadily in straight flight; with independent inputs it does not."""
    def drift(independent):
        p = ne.NavParams.from_config()
        f = ne.NavEKF(np.zeros(2))
        rng = np.random.default_rng(1)
        V, psi, k, b, w = 102.8, 0.8, -0.01, -0.012, np.array([-0.3, -5.1])
        x = np.zeros(2)
        for i in range(6000):
            t = i * 0.1
            Vm = (1 + k) * V + rng.normal(0, 0.5)
            pm = psi + b + rng.normal(0, 0.5 * DEG)
            vg = V * np.array([math.cos(psi), math.sin(psi)]) + w
            if i % 10 == 0:
                f.predict_to(t)
                lin = f._lin if independent and f._lin else (Vm, pm)
                f.m, f.P, _ = ne.update(f.m, f.P, vg + rng.normal(0, 0.2, 2), "gps_vel",
                                        Vm, pm, p, *lin)
            if t + 1e-9 >= f.t + 0.5:
                f.predict_to(t)
            f.add_inputs(Vm, pm)
            x = x + 0.1 * vg
        return abs(f.m[ne.IK])
    assert drift(False) > 0.05
    assert drift(True) < 0.01


# ------------------------------------------------------------ free energy
def test_F_equals_surprise_at_every_update():
    sc = generate(4)
    z = sc.zones.jammed[0]
    legs = [("goto", tuple(z.centroid)), ("orbit", (30 * DEG, 0.5)), ("goto", tuple(sc.base))]
    r = fly(sc, legs, seed=4)
    kinds = {f["kind"] for f in r["fe"]}
    assert {"gps_pos", "gps_vel", "flow"} <= kinds
    assert max(abs(f["F"] - f["surprise"]) for f in r["fe"]) < 1e-8
    assert all(f["complexity"] >= -1e-12 for f in r["fe"])


# ----------------------------------------------------------- observability
def variance_along(P, d):
    """Marginal variance along d. (Not d^T P^-1 d: that is information
    conditional on every other state, including the unmeasured position,
    which dead reckoning ties to b.)"""
    return float(d @ P @ d)


@pytest.mark.parametrize("wind", [0.0, 12.0])
@pytest.mark.parametrize("path", ["straight", "orbit"])
def test_flow_only_never_gains_information_about_heading_bias(wind, path):
    """Amended N2 test 1 (R1 ruling a): with optical flow only, the variance
    along the bias-and-wind-rotation direction does not shrink, straight or
    orbiting (30 deg, so flow keeps reporting)."""
    sc = generate(2)
    sc.zones.jammed, sc.zones.landmarks = [], []
    sc.wind_steady = wind * np.array([0.6, 0.8])
    legs = [("straight", 600.0)] if path == "straight" else \
        [("orbit", (30 * DEG, 2.0))]
    r = fly(sc, legs, seed=3, use=("flow",), heading0=0.3)
    n_flow = sum(f["kind"] == "flow" for f in r["fe"])
    assert n_flow > 50
    # In the filter's frame (wind held as w' = R(b) w), the direction flow
    # cannot see -- raise b, rotate the world wind back -- is the b axis.
    d = np.zeros(ne.N)
    d[ne.IB] = 1.0
    assert variance_along(r["P"][-1], d) >= 0.95 * variance_along(r["P"][0], d)
    # ...while flow does teach the filter about the wind it can see
    assert r["P"][-1][ne.IW, ne.IW].trace() < 0.5 * r["P"][0][ne.IW, ne.IW].trace()


@pytest.mark.parametrize("wind", [0.0, 8.0, 20.0])
def test_one_orbit_with_gps_shrinks_the_calibration_uncertainty_tenfold(wind):
    """Amended N2 test 2: after straight flight the largest calibration
    variance (normalized by the prior) is the unobservable combination; one
    orbit with GPS velocity shrinks it at least 10x."""
    sc = generate(1)
    sc.zones.jammed = []
    sc.wind_steady = wind * np.array([0.6, 0.8])
    r = fly(sc, [("straight", 300.0), ("orbit", (45 * DEG, 1.0)), ("straight", 30.0)],
            seed=2, use=("gps",), heading0=1.0)
    D = np.sqrt(np.diag(r["P"][0])[CAL])

    def lmax(P):
        return np.linalg.eigvalsh(P[np.ix_(CAL, CAL)] / np.outer(D, D)).max()
    before = lmax(r["P"][r["leg"] == 0][-1])
    after = lmax(r["P"][r["leg"] == 2][-1])
    assert before / after >= 10.0


def test_landmark_fixes_through_a_turn_calibrate_heading_inside_a_zone():
    """Amended N2 test 2, zone version: inside a jammed zone, a Landmark
    then an Orbit shrinks the heading-bias variance at least 10x; the same
    orbit with flow only does not."""
    def run(use):
        sc = generate(5)
        sc.zones.jammed = [type(sc.zones.jammed[0])(np.array(
            [[-1e5, -1e5], [1e5, -1e5], [1e5, 1e5], [-1e5, 1e5]]))]
        lm = np.array(sc.base) + np.array([0.0, 20000.0])
        sc.zones.landmarks = [Landmark(lm, "L1")]
        legs = [("goto", (lm[0], lm[1] - 3000.0)), ("goto", tuple(lm)),
                ("orbit", (45 * DEG, 1.0)), ("straight", 20.0)]
        return fly(sc, legs, seed=6, use=use)
    for use, expect_shrink in ((("flow", "landmark"), True), (("flow",), False)):
        r = run(use)
        Pb = r["P"][r["leg"] == 1][0]          # arriving at the landmark
        Pa = r["P"][r["leg"] == 3][-1]
        ratio = Pb[ne.IB, ne.IB] / Pa[ne.IB, ne.IB]
        assert (ratio >= 10.0) if expect_shrink else (ratio < 1.5), (use, ratio)


# ----------------------------------------------------------------- zones
def test_position_covariance_grows_in_a_zone_and_collapses_within_10s_of_exit():
    sc = generate(7)
    z = sc.zones.jammed[0]
    c, b = z.centroid, np.asarray(sc.base)
    d = (c - b) / np.linalg.norm(c - b)
    out = np.clip(c + d * (z.across / 2 + 4000), 1500, sc.area - 1500)
    r = fly(sc, [("goto", tuple(c)), ("goto", tuple(out)), ("straight", 60.0)], seed=7)
    pos_var = r["P"][:, 0, 0] + r["P"][:, 1, 1]
    up = r["gps_up"]
    entry = np.argmax(~up)
    exit_ = entry + np.argmax(up[entry:])
    before = pos_var[entry - 5:entry].mean()
    assert pos_var[exit_ - 1] > 20 * before
    ten = exit_ + int(round(10.0 / (r["t"][1] - r["t"][0])))
    assert pos_var[ten] < 2 * before


# -------------------------------------------------------------- consistency
def _route(sc):
    z = sc.zones.jammed[0]
    c, b = z.centroid, np.asarray(sc.base)
    d = (c - b) / np.linalg.norm(c - b)
    clip = lambda p: tuple(np.clip(p, 1500, sc.area - 1500))
    return [("goto", clip(c - d * (z.across / 2 + 3000))), ("orbit", (45 * DEG, 1.0)),
            ("goto", tuple(c)), ("orbit", (30 * DEG, 1.0)),
            ("goto", clip(c + d * (z.across / 2 + 3000))), ("straight", 60.0),
            ("goto", tuple(b))]


@pytest.fixture(scope="module")
def fifty_runs():
    return [fly(generate(s), _route(generate(s)), seed=s) for s in range(50)]


def _anees(runs, gps_up, every=30, min_runs=10):
    T = max(len(r["t"]) for r in runs)
    out = []
    for i in range(60, T, every):
        e = [nees(r)[i] for r in runs if i < len(r["t"]) and r["gps_up"][i] == gps_up]
        if len(e) >= min_runs:
            lo, hi = chi2.ppf([0.025, 0.975], 6 * len(e)) / len(e)
            out.append((np.mean(e), lo, hi))
    return np.array(out)


@pytest.mark.slow
@pytest.mark.parametrize("gps_up", [True, False], ids=["outside", "inside"])
def test_filter_is_never_overconfident(fifty_runs, gps_up):
    """N2's NEES acceptance test, as ruled (Dec 18 2026): average NEES over
    50 seeds stays below the upper 97.5% chi-square bound at (almost) every
    time, inside and outside zones. The spec's two-sided band is replaced:
    the filter is conservative by design of its gust model (model sec. 11 m)."""
    a = _anees(fifty_runs, gps_up)
    assert np.mean(a[:, 0] <= a[:, 2]) >= 0.95


@pytest.mark.slow
@pytest.mark.parametrize("gps_up", [True, False], ids=["outside", "inside"])
def test_conservatism_stays_bounded(fifty_runs, gps_up):
    """Regression guard, not the acceptance criterion. Daniel ruled (Dec 18
    2026) that N2's NEES criterion is "never overconfident" (the test
    above). As built, the filter is conservative by 15 to 20% (median ANEES
    about 4.9 for 6 states), because its gust model is simpler than the
    truth's. This guard fails if that conservatism grows past 25%, which
    would start to distort the information gains the planner sees (N4)."""
    a = _anees(fifty_runs, gps_up)
    assert np.median(a[:, 0]) >= 0.75 * 6
