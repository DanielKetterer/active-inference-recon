"""N9 batch 1: downburst cells, the two hazard beliefs and the detected triggers
(model sec. 3.3, 5.4; rulings cp to cs)."""

import dataclasses
import math

import numpy as np
import pytest

from aircraft.maneuvers import build_funnel, fly_maneuver
from config import Config, G0, turbulence_sigma
from estimation.traffic_imm import (TrafficIMM, Tracks, kalman_update, mode_dynamics,
                                    to_position, transition_matrix)
from inference.free_energy import discrete_vfe
from reflex.conflict import ConflictBelief, OwnPaths, inside
from reflex.shear import ShearBelief, approach_height, residual_noise
from reflex.triggers import DetectedShear, DetectedTraffic
from world.microburst import Microburst, f_average, f_factor

CFG = Config()


# ------------------------------------------------------------ the downburst
def test_cell_conserves_mass():
    c = Microburst.at(300.0, -200.0, CFG)
    p = np.random.default_rng(0).uniform([-2500, -2500, 5], [2500, 2500, 600], (400, 3))
    h, div = 0.05, 0.0
    for i in range(3):
        e = h * np.eye(3)[i]
        div = div + (c.wind(p + e)[:, i] - c.wind(p - e)[:, i]) / (2 * h)
    assert np.abs(div).max() < 1e-6                        # rates here are about 0.06 /s


def test_cell_peaks_where_the_paper_says():
    """TM-100632: strongest outflow at r = 1.1212 R and z = 0.22 z*."""
    c = Microburst.at(0.0, 0.0, CFG)
    r, z = np.meshgrid(np.linspace(1, 3000, 3000), np.linspace(1, 300, 300), indexing="ij")
    u = c.wind(np.stack([r, 0 * r, z], -1))[..., 0]
    i = np.unravel_index(u.argmax(), u.shape)
    assert u.max() == pytest.approx(CFG.microburst.max_outflow, rel=2e-3)
    assert r[i] / c.R == pytest.approx(1.1212, abs=2e-3)
    assert z[i] / c.z_star == pytest.approx(0.22, abs=5e-3)


def test_cell_is_still_at_the_ground_and_sinks_at_the_core():
    c = Microburst.at(0.0, 0.0, CFG)
    assert np.allclose(c.wind([[700.0, 200.0, 0.0], [0.0, 0.0, 0.0]]), 0.0, atol=1e-12)
    assert np.allclose(c.wind([0.0, 0.0, 100.0])[:2], 0.0) and c.wind([0.0, 0.0, 100.0])[2] < -2


def test_f_factor_sign_and_size():
    """Headwind first, then tailwind: energy is gained on entry and lost at the core."""
    c, V = Microburst.at(0.0, 0.0, CFG), 53.0
    v = np.array([V, 0.0, 0.0])
    assert f_factor(c, [-2200.0, 0, 80], v, V) < 0 < f_factor(c, [0.0, 0, 80], v, V)
    # through the axis dW_x/dt = V lambda / 2 x the height profile
    prof = math.exp(-80 / c.z_star) - math.exp(-80 / c.eps)
    want = V * c.lam / 2 * prof / G0 - c.wind([0.0, 0, 80])[2] / V
    assert f_factor(c, [0.0, 0, 80], v, V) == pytest.approx(want, rel=1e-6)
    # the same whichever way the core is crossed
    assert f_factor(c, [0.0, 0, 80], -v, V) == pytest.approx(want, rel=1e-6)
    assert f_average(c, -500, 0, 80, 0.0, V) > CFG.microburst.f_factor_alert


# ------------------------------------------------------------ the conflict belief
def _track(m, P=None, mu=None, cfg=CFG):
    f = TrafficIMM(np.zeros(3), np.eye(3), cfg=cfg)
    f.m = np.repeat(np.asarray(m, float)[None], 4, 0)
    f.P = np.repeat((np.diag([30.0, 30, 30, 3, 3, 1]) ** 2 if P is None else P)[None], 4, 0)
    f.mu = np.full(4, 0.25) if mu is None else np.asarray(mu, float)
    return f


def _tracks(*fs):
    t = Tracks(CFG)
    t.live = dict(enumerate(fs))
    return t


def _straight(speed, n_man=1):
    def own(tau, z):
        p = np.zeros((n_man, len(tau), len(z), 3))
        p[..., 0] = speed * tau[None, :, None]
        return p
    return own


@pytest.mark.parametrize("m, sd, mu, lo, hi", [
    # still inside at the end of the horizon; past and gone by then; safe unless
    # it leaves the straight line it is certainly on now
    ([2100.0, 650.0, 100.0, -100.0, 0.0, 0.0], (30, 30, 30, 3, 3, 1), (0.1, 0.5, 0.2, 0.2), 0.2, 0.95),
    ([1000.0, 550.0, 110.0, -100.0, 0.0, 0.0], (60, 60, 30, 3, 3, 1), (0.1, 0.5, 0.2, 0.2), 0.2, 0.95),
    ([1800.0, 730.0, 0.0, -100.0, 0.0, 0.0], (10, 10, 10, 1, 1, 0.2), (1.0, 0.0, 0.0, 0.0), 0.02, 0.2)])
def test_conflict_matches_a_slow_count(m, sd, mu, lo, hi):
    """Against a loop over single intruders, one at a time, written apart."""
    cfg = Config()
    cfg.reflex = dataclasses.replace(cfg.reflex, samples=2000)
    f = _track(m, np.diag(np.array(sd, float)) ** 2, mu)
    b = ConflictBelief(cfg, 3)
    b.refresh(0.0, _tracks(f))
    p = b.probability(0.0, _straight(100.0))[0]
    rng, dt = np.random.default_rng(11), 0.25
    (F, Q), Pi, hits, n = mode_dynamics(cfg, dt), transition_matrix(cfg, dt), 0, 3000
    L = np.linalg.cholesky(Q + 1e-12 * np.eye(6))
    for _ in range(n):
        j = rng.choice(4, p=mu)
        x = rng.multivariate_normal(f.m[j], f.P[j])
        for k in range(int(cfg.reflex.T_h / dt) + 1):
            if math.hypot(x[0] - 100.0 * k * dt, x[1]) < 670.56 and abs(x[2]) < 137.16:
                hits += 1
                break
            j = rng.choice(4, p=Pi[j])
            x = F[j] @ x + L[j] @ rng.standard_normal(6)
    q = hits / n
    assert lo < q < hi
    assert abs(p - q) < 3.5 * math.sqrt(q * (1 - q) * (1 / n + 1 / 2000))


def test_same_futures_for_every_maneuver_and_every_tick():
    b = ConflictBelief(CFG, 0)
    tr = _tracks(_track([2100.0, 650.0, 100.0, -100.0, 0.0, 0.0]))
    b.refresh(0.0, tr)
    p = b.probability(0.0, _straight(100.0, 3))
    assert p[0] == p[1] == p[2]
    b.refresh(0.0, tr)                                           # nothing learned, nothing moves
    assert b.probability(0.0, _straight(100.0, 3))[0] == p[0]


def test_two_intruders_combine_as_either_one():
    one = _track([2100.0, 650.0, 100.0, -100.0, 0.0, 0.0])
    two = _track([1500.0, -900.0, 0.0, -60.0, 20.0, 0.0])
    p = []
    for live in ({0: one}, {1: two}, {0: one, 1: two}):
        b, t = ConflictBelief(CFG, 0), Tracks(CFG)
        t.live = live
        b.refresh(0.0, t)
        p.append(b.probability(0.0, _straight(100.0))[0])
    assert 0 < p[0] < 1 and 0 < p[1] < 1
    assert p[2] == pytest.approx(1 - (1 - p[0]) * (1 - p[1]), abs=1e-12)


def test_the_reflex_volume_sits_inside_the_tactical_one():
    r, t = CFG.reflex, CFG.tactical
    assert r.nmac_horizontal < r.sep_horizontal < t.sep_horizontal
    assert r.nmac_vertical < r.sep_vertical < t.sep_vertical
    assert inside(CFG, np.array([600.0, 0, 100])) and not inside(CFG, np.array([600.0, 0, 140])) \
        and not inside(CFG, np.array([500.0, 500, 0]))


def _forecasts(n, seed, lead=4):
    """(forecast, outcome) for intruders drawn from the tracker's own model, seen
    by the real sensor model for `lead`..12 s."""
    out = []
    rng = np.random.default_rng(seed)
    (F1, Q1), P1 = mode_dynamics(CFG, 0.25), transition_matrix(CFG, 0.25)
    L1, s = np.linalg.cholesky(Q1 + 1e-12 * np.eye(6)), CFG.sensors
    for i in range(n):
        j, seen = int(rng.integers(4)), int(rng.integers(lead, 12))
        t_meet = seen + rng.uniform(2, 16)
        psi, v = rng.uniform(-math.pi, math.pi), rng.uniform(50, 110)
        miss = rng.normal(0, 700, 2)
        x = np.r_[100 * t_meet + miss[0] - v * math.cos(psi) * t_meet,
                  miss[1] - v * math.sin(psi) * t_meet, rng.normal(0, 150),
                  v * math.cos(psi), v * math.sin(psi), 0.0]
        track, hit = None, False
        for k in range(int((seen + CFG.reflex.T_h) * 4) + 1):
            t = k / 4
            own = np.array([100.0 * t, 0.0, 0.0])
            rel = x[:3] - own
            if k % 4 == 0 and t <= seen:
                r = np.linalg.norm(rel)
                ret = {"range": r + rng.normal(0, s.traffic_range_std),
                       "bearing": math.atan2(rel[1], rel[0]) + rng.normal(0, s.traffic_bearing_std),
                       "elevation": math.asin(rel[2] / r) + rng.normal(0, s.traffic_elevation_std)}
                z, R = to_position(CFG, ret, own, 0.0)
                if track is None:
                    track = TrafficIMM(z, R, t, CFG)
                else:
                    track.predict(t - track.t)
                    track.update(z, R)
            if t == seen:
                b = ConflictBelief(CFG, seed * 10000 + i)
                b.refresh(t, _tracks(track))
                p = b.probability(t, lambda tau, z: own + np.stack(
                    [100.0 * tau, 0 * tau, 0 * tau], -1)[None, :, None] + np.zeros((1, 1, len(z), 1)))[0]
            if t >= seen:
                hit |= bool(inside(CFG, rel))
            j = int(rng.choice(4, p=P1[j]))
            x = F1[j] @ x + L1[j] @ rng.standard_normal(6)
        out.append((p, hit))
    return np.array(out, float)


def test_conflict_forecasts_come_true_as_often_as_they_say():
    """Reliability: in each third of the forecasts, the mean forecast and the share
    that came true agree within 3 standard errors."""
    d = _forecasts(500, 1)
    for part in np.array_split(d[np.argsort(d[:, 0])], 3):
        se = math.sqrt(max((part[:, 0] * (1 - part[:, 0])).mean(), 0.01) / len(part))
        assert abs(part[:, 0].mean() - part[:, 1].mean()) < 3 * se, (part.mean(0), se)
    assert d[:, 0].std() > 0.25                                  # it does tell cases apart


def test_intent_belief_free_energy_equals_surprise():
    """Spec test 6, conflict: F at the intent posterior is the surprise, and any
    other belief has more."""
    f = _track([2100.0, 650.0, 100.0, -100.0, 0.0, 0.0], mu=[0.4, 0.3, 0.2, 0.1])
    f.predict(1.0)
    prior, m, P = f.mu.copy(), f.m.copy(), f.P.copy()
    z, R = f.m[1][:3] + [40.0, 30, -20], np.diag([50.0, 40, 40]) ** 2
    like = np.exp(kalman_update(m, P, z, R)[2])
    surprise = f.update(z, R)
    assert discrete_vfe(f.mu, prior, like)["F"] == pytest.approx(surprise, abs=1e-9)
    assert discrete_vfe(prior, prior, like)["F"] > surprise + 1e-4


# ------------------------------------------------------------ own paths from funnels
@pytest.fixture(scope="module")
def funnels():
    return {n: build_funnel(n, cfg=CFG, runs=60, seed=5)[0]
            for n in ("continue", "break_left", "pull_up")}


@pytest.mark.parametrize("name", ["break_left", "pull_up"])
def test_own_path_is_where_the_aircraft_goes(funnels, name):
    """In the world frame, at another heading: the 6-DOF flight itself."""
    paths, out = OwnPaths.of(funnels), fly_maneuver(name, 30, cfg=CFG, seed=77)
    psi = 2.0
    tau = out["t"][::4]
    own = paths([500.0, -300.0, 6000.0], psi, names=(name,))(tau, np.zeros((1, 3)))[0, :, 0]
    along, right, up = np.moveaxis(out["track"][::4].mean(axis=1), -1, 0)
    want = np.stack([500 + math.cos(psi) * along + math.sin(psi) * right,
                     -300 + math.sin(psi) * along - math.cos(psi) * right, 6000 + up], -1)
    k = [int(np.argmin(np.abs(funnels[name].t - a))) for a in tau]
    sd = np.sqrt(np.trace(funnels[name].cov[k], axis1=1, axis2=2))
    # two means of 30 runs each (the funnel fits its mean on half of its 60)
    assert (np.linalg.norm(own - want, axis=1) < 3.5 * sd * math.sqrt(2 / 30) + 1.0).all()
    # left is counter-clockwise from the heading
    d = own[-1, :2] - own[0, :2]
    left = -math.sin(psi) * d[0] + math.cos(psi) * d[1]
    assert (left > 300) if name == "break_left" else (abs(left) < 30 and up[-1] > 200)


def test_own_path_spread_is_the_funnels(funnels):
    z = np.random.default_rng(0).standard_normal((20000, 3))
    p = OwnPaths.of(funnels)([0, 0, 0], 0.0, names=("pull_up",))(np.array([6.0]), z)[0, 0]
    f = funnels["pull_up"]
    k = int(np.flatnonzero(np.isclose(f.t, 6.0))[0])
    assert np.allclose(p.std(0), np.sqrt(np.diag(f.cov[k])), rtol=0.03)


def test_continue_keeps_the_turn_it_is_in(funnels):
    w, tau = 0.08, np.linspace(0, 10, 11)
    p = OwnPaths.of(funnels)([0, 0, 0], 0.5, turn=w, climb=3.0, names=("continue",))(tau, np.zeros((1, 3)))[0, :, 0]
    V = funnels["continue"].mean[-1, 0] / funnels["continue"].t[-1]
    want = np.stack([V / w * (np.sin(0.5 + w * tau) - math.sin(0.5)),
                     -V / w * (np.cos(0.5 + w * tau) - math.cos(0.5)), 3.0 * tau], -1)
    assert np.abs(p - want).max() < 12.0


# ------------------------------------------------------------ the shear belief
def _gust_cov(cfg, sigma, V, t, axis):
    """Dryden autocovariance, from the textbook formula rather than the filter."""
    tau = V * np.abs(t[:, None] - t[None]) / cfg.atmosphere.dryden_L
    return sigma ** 2 * np.exp(-tau) * (1.0 if axis == "u" else 1 - tau / 2)


def _small():
    c = Config()
    c.reflex = dataclasses.replace(c.reflex, shear_strengths=(10.0, 20.0), shear_radii=(1000.0,),
                                   shear_spacing=500.0)
    c.approach = dataclasses.replace(c.approach, length=2000.0)
    return c


def test_shear_belief_is_exact():
    """Spec test 6, shear. Against the joint Gaussian density of the whole history
    under each cell, built from covariance matrices: same posterior, and the
    summed surprise is the exact -ln p(history)."""
    from scipy.stats import multivariate_normal as mvn
    cfg, V, sigma = _small(), 53.0, 1.2
    b = ShearBelief(cfg, V, sigma=sigma, prior=0.3)
    n, dt = 80, 1.0 / cfg.sensors.air_rate
    t = np.arange(n) * dt
    s, z = V * t, np.array([approach_height(cfg, V * k) for k in t])
    rng, cov = np.random.default_rng(4), []
    for axis, noise in zip("uv", residual_noise(cfg, V)):
        cov.append(20.0 ** 2 + _gust_cov(cfg, sigma, V, t, axis) + noise ** 2 * np.eye(n))
    true = 5
    W = b.wind(s[:, None], z[:, None])                              # (2, n, cells)
    y = [rng.multivariate_normal(W[i, :, true] + 2.0, cov[i] - 400.0) for i in range(2)]
    total = sum(b.update(s[k], z[k], y[0][k], y[1][k]) for k in range(n))
    ll = np.array([sum(mvn.logpdf(y[i], mean=m[i], cov=cov[i]) for i in range(2))
                   for m in [np.zeros((2, n))] + [W[:, :, c] for c in range(W.shape[2])]])
    prior = np.exp(b.ln_prior)
    want = discrete_vfe(prior, prior, np.exp(ll - ll.max()))["surprise"] - ll.max()
    post = prior * np.exp(ll - ll.max())
    assert np.allclose(b.q, post / post.sum(), atol=1e-7)
    assert total == pytest.approx(want, abs=1e-5)
    assert 0.02 < b.p_cell() < 0.999999 or b.q.max() < 1            # not a degenerate case


def test_shear_free_energy_equals_surprise_at_the_posterior():
    cfg = _small()
    b = ShearBelief(cfg, 53.0, sigma=1.2, prior=0.3)
    for k in range(30):
        b.update(5.3 * k, 200.0, 0.0, 0.0)
    prior = b.q
    before = b.ln_q.copy()
    surprise = b.update(159.0, 199.0, -1.5, 0.3)
    like = np.exp(b.ln_q - before - surprise)                        # p(o | cell), from Bayes
    assert discrete_vfe(b.q, prior, like)["F"] == pytest.approx(surprise, abs=1e-9)
    assert discrete_vfe(prior, prior, like)["F"] > surprise


def test_the_hazard_stretch_is_where_f_averages_above_the_alert():
    cfg, V = Config(), 53.0
    b = ShearBelief(cfg, V)
    i = np.flatnonzero((b.centre == 2500) & (b.strength == 20) & (b.radius == 1000))[0]
    c = Microburst.at(2500.0, 0.0, cfg, u_max=20.0)
    d = np.array([1.0, 0.0, -math.tan(cfg.approach.glide_slope)])

    def ahead(s0):
        s = np.arange(s0, s0 + 1000.1, 10.0)
        p = np.array([s0, 0, approach_height(cfg, s0)]) + (s - s0)[:, None] * d
        W = c.wind(p)
        return np.trapezoid(np.gradient(W[:, 0], 10.0) * V / G0 - W[:, 2] / V, s) / 1000.0
    a = cfg.microburst.f_factor_alert
    assert ahead(b.first[i] - 50) < a < ahead(b.first[i] + 50)
    assert ahead(b.last[i] - 50) > a > ahead(b.last[i] + 50)
    assert np.isnan(b.first[(b.strength == 5) & (b.radius == 1400)]).all()   # weak cells: never
    # with that cell certain, the hazard starts T_h ahead of the stretch and ends with it
    b.ln_q[:] = -np.inf
    b.ln_q[1 + i] = 0.0
    early = b.first[i] - V * cfg.reflex.T_h
    assert [b.p_hazard(x) for x in (early - 5, early + 5, b.last[i] - 5, b.last[i] + 5)] == [0, 1, 1, 0]


def _history(cfg, V, sigma, cell, rng, s_end, bias=0.0):
    """Residuals along the approach from the generative model."""
    dt, gust = 1.0 / cfg.sensors.air_rate, []
    n = int(s_end / V / dt)
    t = np.arange(n) * dt
    for axis in "uv":
        gust.append(np.linalg.cholesky(_gust_cov(cfg, sigma, V, t, axis) + 1e-9 * np.eye(n))
                    @ rng.standard_normal(n))
    s = V * t
    z = np.array([approach_height(cfg, a) for a in s])
    w = np.zeros((n, 3)) if cell is None else cell.wind(np.stack([s, 0 * s, z], -1))
    n1, n2 = residual_noise(cfg, V)
    return s, z, w[:, 0] + gust[0] + bias + rng.normal(0, n1, n), \
        w[:, 2] + gust[1] + rng.normal(0, 0.5) + rng.normal(0, n2, n)


def test_shear_belief_is_calibrated():
    """Cells drawn from the prior the belief holds: P(cell) comes true as often as it says."""
    cfg, V, sigma, prior = Config(), 53.0, turbulence_sigma(CFG, "light", h=0.0), 0.5
    rng, rows = np.random.default_rng(8), []
    for i in range(150):
        cell = Microburst.at(rng.uniform(0, cfg.approach.length + cfg.microburst.radius), 0.0, cfg,
                             u_max=rng.choice(cfg.reflex.shear_strengths),
                             R=rng.choice(cfg.reflex.shear_radii)) if rng.random() < prior else None
        b = ShearBelief(cfg, V, prior=prior, sigma=sigma)
        for row in zip(*_history(cfg, V, sigma, cell, rng, 2500.0)):
            b.update(*row)
        rows.append((b.p_cell(), cell is not None))
    d = np.array(rows, float)
    for part in np.array_split(d[np.argsort(d[:, 0])], 3):
        se = math.sqrt(max((part[:, 0] * (1 - part[:, 0])).mean(), 0.01) / len(part))
        assert abs(part[:, 0].mean() - part[:, 1].mean()) < 3 * se, (part.mean(0), se)


def shear_leads(n=30, u=20.0, x=2500.0, seed=5, cfg=CFG, V=53.0):
    """Distance before the core at which each trigger first fires, (inferred, detected);
    nan if it never does. The aircraft holds ground speed, so airspeed is V less the tailwind."""
    sigma, rng, out = turbulence_sigma(cfg, "light", h=0.0), np.random.default_rng(seed), []
    r = cfg.reflex
    for _ in range(n):
        b, d = ShearBelief(cfg, V, sigma=sigma), DetectedShear(V, cfg)
        first = [math.nan, math.nan]
        for s, z, a, w in zip(*_history(cfg, V, sigma, Microburst.at(x, 0, cfg, u_max=u), rng, x + 1500)):
            b.update(s, z, a, w)
            hit = b.p_hazard(s) > r.theta_default * math.exp((r.pi_tactical - r.pi_0) / r.kappa), \
                d.sample(V - a)
            first = [x - s if math.isnan(f) and h else f for f, h in zip(first, hit)]
        out.append(first)
    return np.array(out)


def test_belief_sees_the_headwind_before_the_airspeed_falls():
    """The inferred trigger's whole point (spec): it fires before the measured one."""
    d = shear_leads(20)
    print("before the core, m: inferred", np.nanpercentile(d[:, 0], [10, 50, 90]).round(),
          "detected", np.nanpercentile(d[:, 1], [10, 50, 90]).round())
    assert np.isfinite(d[:, 0]).all()
    late = np.where(np.isfinite(d[:, 1]), d[:, 1], -1500.0)
    assert np.median(d[:, 0] - late) > 500.0


# ------------------------------------------------------------ the detected triggers
def _ret(r, bearing=0.0):
    return {"range": r, "bearing": bearing, "elevation": 0.0}


def test_detected_traffic_needs_both_near_and_closing():
    d = DetectedTraffic(CFG)
    assert not d.sweep([_ret(1700)])
    assert not d.sweep([_ret(1520)])                     # closing, still outside
    assert d.sweep([_ret(1400)])                         # inside and closing
    assert not d.sweep([_ret(1450)])                     # inside, opening
    assert not DetectedTraffic(CFG).sweep([_ret(900)])   # one return says nothing of closing


def test_detected_traffic_tells_two_intruders_apart():
    d = DetectedTraffic(CFG)
    d.sweep([_ret(1300, 1.0), _ret(1450, -1.0)])
    assert not d.sweep([_ret(1350, 1.0), _ret(1500, -1.0)])   # both opening


def test_detected_shear_waits_for_a_sustained_loss():
    d = DetectedShear(53.0, CFG)
    assert not any(d.sample(53.0) for _ in range(20))
    assert not d.sample(45.0)                            # one bad sample is not a loss
    assert any(d.sample(49.0) for _ in range(12))
    assert not any(DetectedShear(53.0, CFG).sample(58.0) for _ in range(20))   # a gain is not a loss
