"""N8 spec test 1 (rulings i and bv; setup fixed in hypotheses.md, "N8.
Tracker test"): the IMM's intent probabilities against the exact answer."""

import dataclasses
import math

import numpy as np
import pytest

from config import Config
from estimation.traffic_imm import (TrafficIMM, associate, initial, kalman_update,
                                    mode_dynamics, to_position, transition_matrix,
                                    LEFT, RIGHT, STRAIGHT, VERTICAL)

TRACKS, RETURNS, DT = 50, 8, 1.0


def _return(cfg, pos, rng=None):
    """What the sensor would report of a position, seen from the origin."""
    s, r = cfg.sensors, float(np.linalg.norm(pos))
    n = rng.normal(size=3) if rng is not None else np.zeros(3)
    return {"range": r + n[0] * s.traffic_range_std,
            "bearing": math.atan2(pos[1], pos[0]) + n[1] * s.traffic_bearing_std,
            "elevation": math.asin(pos[2] / r) + n[2] * s.traffic_elevation_std}


def _track(cfg, rng, returns=RETURNS):
    """Returns [(z, R)] of an intruder drawn from the tracker's own model."""
    tr = cfg.traffic
    r, th = rng.uniform(2000, 6000), rng.uniform(-math.pi, math.pi)
    x = np.r_[r * math.cos(th), r * math.sin(th), rng.normal(0, 200),
              rng.normal(0, tr.init_speed_std, 2), rng.normal(0, tr.init_vz_std)]
    (F, Q), Pi, j = mode_dynamics(cfg, DT), transition_matrix(cfg, DT), rng.integers(4)
    out = [to_position(cfg, _return(cfg, x[:3], rng), np.zeros(3), 0.0)]
    for _ in range(returns - 1):
        j = rng.choice(4, p=Pi[j])
        x = F[j] @ x + np.linalg.cholesky(Q[j]) @ rng.normal(size=6)
        out.append(to_position(cfg, _return(cfg, x[:3], rng), np.zeros(3), 0.0))
    return out


def _enumerated(cfg, zs):
    """Exact intent probabilities after each return: every mode sequence kept,
    one Kalman filter each. Shares no filtering loop with the IMM."""
    (F, Q), logPi = mode_dynamics(cfg, DT), np.log(transition_matrix(cfg, DT))
    m, P = initial(cfg, *zs[0])
    m, P = np.repeat(m[None], 4, 0), np.repeat(P[None], 4, 0)
    lw, last = np.full(4, math.log(0.25)), np.arange(4)
    out = [np.full(4, 0.25)]
    for z, R in zs[1:]:
        m, P, lw = (np.concatenate(v) for v in zip(*(
            (m @ F[j].T, F[j] @ P @ F[j].T + Q[j], lw + logPi[last, j]) for j in range(4))))
        last = np.repeat(np.arange(4), len(last))
        m, P, ll = kalman_update(m, P, z, R)
        lw = lw + ll
        w = np.exp(lw - lw.max())
        out.append(np.bincount(last, w, 4) / w.sum())
    assert len(lw) == 4 ** len(zs)
    return np.array(out)


def _reference(cfg, zs, depth):
    """Nearly exact, for tracks too long to enumerate: merge only sequences
    whose last `depth` - 1 modes agree. Equal to `_enumerated` up to `depth`
    returns; beyond that, trust it only as far as two depths agree."""
    (F, Q), logPi = mode_dynamics(cfg, DT), np.log(transition_matrix(cfg, DT))
    m, P = initial(cfg, *zs[0])
    m, P = np.repeat(m[None], 4, 0), np.repeat(P[None], 4, 0)
    lw, held, out = np.full(4, math.log(0.25)), 1, [np.full(4, 0.25)]
    for z, R in zs[1:]:
        if held == depth:                      # drop the oldest mode: index is oldest first
            k = 4 ** (depth - 1)
            w = np.exp(lw - lw.max()).reshape(4, k)
            s = np.maximum(w.sum(0), 1e-300)
            w = w / s
            M = m.reshape(4, k, 6)
            m = np.einsum("ok,oka->ka", w, M)
            d = M - m
            P = np.einsum("ok,okab->kab", w, P.reshape(4, k, 6, 6)) \
                + np.einsum("ok,oka,okb->kab", w, d, d)
            lw, held = np.log(s), held - 1
        last = np.arange(len(lw)) % 4
        m = np.einsum("jab,kb->kja", F, m).reshape(-1, 6)
        P = (F[None] @ P[:, None] @ np.swapaxes(F, 1, 2)[None] + Q[None]).reshape(-1, 6, 6)
        lw, held = (lw[:, None] + logPi[last]).ravel(), held + 1
        m, P, ll = kalman_update(m, P, z, R)
        lw = lw + ll
        w = np.exp(lw - lw.max())
        out.append(w.reshape(-1, 4).sum(0) / w.sum())
    return np.array(out)


def _imm(cfg, zs):
    f = TrafficIMM(*zs[0], cfg=cfg)
    out = [f.mu.copy()]
    for z, R in zs[1:]:
        f.predict(DT)
        f.update(z, R)
        out.append(f.mu.copy())
    return np.array(out)


def errors(cfg, tracks=TRACKS, seed=0, returns=RETURNS):
    """(tracks, returns): the largest of the four intents' absolute errors."""
    rng = np.random.default_rng(seed)
    e, sure = [], []
    for _ in range(tracks):
        zs = _track(cfg, rng, returns)
        exact = _enumerated(cfg, zs)
        e.append(np.abs(_imm(cfg, zs) - exact).max(1))
        sure.append(exact.max(1))
    return np.array(e), np.array(sure)


def long_errors(cfg, returns=31):
    """Errors over 30 s against `_reference` at depth 7, the exact top intent,
    and how far depths 6 and 7 disagree."""
    rng, e, sure, gap = np.random.default_rng(0), [], [], []
    for _ in range(TRACKS):
        zs = _track(cfg, rng, returns)
        r6, r7 = _reference(cfg, zs, 6), _reference(cfg, zs, 7)
        gap.append(np.abs(r6 - r7).max(1))
        e.append(np.abs(_imm(cfg, zs) - r7).max(1))
        sure.append(r7.max(1))
    return np.array(e), np.array(sure), np.array(gap)


@pytest.fixture(scope="module")
def scored():
    return errors(Config())


def test_mode_probabilities_match_enumeration(scored):
    """The spec test. Mean at most 0.05, largest at most 0.15 (ruling bv).
    Weak as registered: in 8 s the returns hardly tell the intents apart, so
    three of four deliberate defects also pass it (hypotheses.md, "N8. Tracker
    test"). The tests below catch them."""
    e, _ = scored
    assert e.shape == (TRACKS, RETURNS)
    assert e.mean() <= 0.05
    assert e.max() <= 0.15


def test_imm_is_exact_before_it_has_to_merge():
    """Through the second return there is one filter per mode and nothing to
    merge, so the IMM must equal the enumeration to rounding."""
    e, _ = errors(Config(), tracks=10, returns=2)
    assert e.max() < 1e-9


@pytest.mark.slow
@pytest.mark.xfail(strict=True, reason=(
    "Recorded failure (Dec 22 2026, ruling bw): on 30 s tracks the mean error passes "
    "(0.012) and the largest does not (0.21 against 0.15), at 3 of 1,550 returns."))
def test_mode_probabilities_match_the_reference_over_the_planning_horizon():
    """The spec test at the length the planner looks ahead, same limits."""
    e, _, gap = long_errors(Config())
    assert e.mean() <= 0.05 and gap.max() < 0.05
    assert e.max() <= 0.15


def test_the_long_reference_is_the_enumeration_while_it_can_be():
    cfg = Config()
    zs = _track(cfg, np.random.default_rng(3), 6)
    assert np.allclose(_reference(cfg, zs, 6), _enumerated(cfg, zs), rtol=0, atol=1e-12)


def test_mixing_keeps_the_mean_and_spread_of_what_it_merges():
    """Each mode's merged start, by an explicit loop over what is merged."""
    cfg, rng = Config(), np.random.default_rng(0)
    f = TrafficIMM(np.array([3000.0, 0, 0]), np.eye(3) * 2500, cfg=cfg)
    f.m = f.m + rng.normal(0, 60, (4, 6))
    f.mu = np.array([0.4, 0.3, 0.2, 0.1])
    m, P, mu, Pi = f.m.copy(), f.P.copy(), f.mu.copy(), transition_matrix(cfg, 1.0)
    F, Q = mode_dynamics(cfg, 1.0)
    f.predict(1.0)
    for j in range(4):
        w = [mu[i] * Pi[i, j] for i in range(4)]
        assert f.mu[j] == pytest.approx(sum(w))
        mean = sum(w[i] * m[i] for i in range(4)) / sum(w)
        second = sum(w[i] * (P[i] + np.outer(m[i], m[i])) for i in range(4)) / sum(w)
        cov = second - np.outer(mean, mean)
        assert np.allclose(f.m[j], F[j] @ mean, atol=1e-8)
        assert np.allclose(f.P[j], F[j] @ cov @ F[j].T + Q[j], atol=1e-6)


@pytest.mark.parametrize("mode", [STRAIGHT, LEFT, RIGHT, VERTICAL])
def test_a_clear_intent_is_recognised(mode):
    """An intruder flown by plain geometry, not by the filter's matrices."""
    cfg, w = Config(), {LEFT: math.radians(3), RIGHT: -math.radians(3)}.get(mode, 0.0)
    f, psi, pos = None, 2.0, np.array([3000.0, 500.0, 0.0])
    for k in range(400):                                      # 40 s at 0.1 s
        if k % 10 == 0:
            z = to_position(cfg, _return(cfg, pos), np.zeros(3), 0.0)
            if f is None:
                f = TrafficIMM(*z, cfg=cfg)
            else:
                f.predict(1.0)
                f.update(*z)
        psi += 0.1 * w
        pos = pos + 0.1 * np.array([90 * math.cos(psi), 90 * math.sin(psi),
                                    10.0 if mode == VERTICAL else 0.0])
    assert f.mu.argmax() == mode and f.mu[mode] > 0.7


def test_conversion_puts_the_return_where_the_intruder_is():
    cfg, own, psi = Config(), np.array([100.0, -50.0, 6000.0]), 0.7
    rel = np.array([3000.0, 2000.0, 400.0])
    ret = _return(cfg, rel)
    ret["bearing"] -= psi
    z, R = to_position(cfg, ret, own, psi)
    assert z == pytest.approx(own + rel, abs=1e-6)
    rng = np.random.default_rng(1)
    Z = np.array([to_position(cfg, _return(cfg, rel, rng), own, 0.0)[0] for _ in range(20000)])
    assert np.allclose(np.cov(Z.T), R, atol=0.04 * R.max())


def test_missed_returns_widen_the_track_and_forget_the_intent():
    cfg = Config()
    f = TrafficIMM(np.array([3000.0, 0, 0]), np.eye(3) * 2500, cfg=cfg)
    f.mu = np.array([0.97, 0.01, 0.01, 0.01])
    before = np.trace(f.moments()[1][:3, :3])
    for _ in range(20):
        f.predict(1.0)
    assert np.trace(f.moments()[1][:3, :3]) > before
    assert f.mu.sum() == pytest.approx(1.0) and 0.25 < f.mu[0] < 0.97


def test_surprise_is_that_of_the_mixture():
    cfg = Config()
    f = TrafficIMM(np.array([3000.0, 0, 0]), np.eye(3) * 2500, cfg=cfg)
    f.predict(1.0)
    z, R = np.array([3040.0, 30.0, 10.0]), np.eye(3) * 900
    p = sum(mu * np.exp(-0.5 * (z - m[:3]) @ np.linalg.inv(P[:3, :3] + R) @ (z - m[:3]))
            / math.sqrt(np.linalg.det(2 * math.pi * (P[:3, :3] + R)))
            for mu, m, P in zip(f.mu, f.m, f.P))
    assert f.update(z, R) == pytest.approx(-math.log(p), abs=1e-10)


def test_association_is_nearest_first_and_gated():
    cfg, R = Config(), np.eye(3) * 2500
    tracks = [TrafficIMM(np.array([x, 0.0, 0.0]), R, cfg=cfg) for x in (3000.0, 3200.0)]
    near, mid, far = (np.array([x, 0.0, 0.0]) for x in (3190.0, 3120.0, 9000.0))
    got, left = associate(tracks, [(near, R), (mid, R), (far, R)], cfg.traffic.gate)
    assert got == {1: 0, 0: 1} and left == [2]


if __name__ == "__main__":
    cfg = Config()
    fast = dataclasses.replace(cfg, traffic=dataclasses.replace(cfg.traffic, sojourn=10.0))
    for name, c in (("scored", cfg), ("four times the switching (not scored)", fast)):
        e, sure = errors(c)
        print(f"{name}: mean {e.mean():.4f}, largest {e.max():.4f}; by return "
              f"{np.round(e.mean(0), 3).tolist()}; largest by return {np.round(e.max(0), 3).tolist()};"
              f" exact top intent at the end, mean {sure[:, -1].mean():.2f}")
    e, sure, gap = long_errors(cfg)
    print(f"30 s tracks (recorded failure): mean {e.mean():.4f}, largest {e.max():.4f}, over 0.15 in "
          f"{(e > 0.15).sum()} of {e.size} returns on {(e > 0.15).any(1).sum()} tracks; reference "
          f"good to {gap.max():.4f}; top intent at the end, mean {sure[:, -1].mean():.2f}")
