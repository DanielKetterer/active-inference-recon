"""Carried over from the maze (tests/test_vfe.py), minus the maze-model tests.
The pymdp cross-check returns in N4 on this project's own model."""

import numpy as np
import pytest

from inference.free_energy import (discrete_vfe, gaussian_kl, gaussian_surprise,
                                   gaussian_vfe, minimize_discrete_vfe)


def random_problem(rng, n=12):
    prior = rng.dirichlet(np.ones(n))
    lik = rng.uniform(0.01, 1.0, n)
    post = prior * lik / (prior * lik).sum()
    surprise = -np.log((prior * lik).sum())
    return prior, lik, post, surprise


def test_F_equals_surprise_at_exact_posterior():
    rng = np.random.default_rng(0)
    for _ in range(50):
        prior, lik, post, surprise = random_problem(rng)
        v = discrete_vfe(post, prior, lik)
        assert np.isclose(v["F"], surprise, atol=1e-12)
        assert np.isclose(v["surprise"], surprise, atol=1e-12)


def test_F_bounds_surprise_and_gap_is_KL():
    rng = np.random.default_rng(1)
    for _ in range(50):
        prior, lik, post, surprise = random_problem(rng)
        q = rng.dirichlet(np.ones(len(prior)))
        F = discrete_vfe(q, prior, lik)["F"]
        kl = np.sum(q * (np.log(q) - np.log(post)))
        assert F >= surprise - 1e-12
        assert np.isclose(F - surprise, kl, atol=1e-10)


def test_complexity_minus_accuracy_identity():
    rng = np.random.default_rng(2)
    prior, lik, _, _ = random_problem(rng)
    q = rng.dirichlet(np.ones(len(prior)))
    v = discrete_vfe(q, prior, lik)
    direct = np.sum(q * (np.log(q) - np.log(prior * lik)))      # E_q[ln q - ln p(o,s)]
    assert np.isclose(v["F"], direct) and np.isclose(v["F"], v["complexity"] - v["accuracy"])
    assert v["complexity"] >= 0


def test_descent_is_monotone_and_lands_on_bayes():
    rng = np.random.default_rng(3)
    for step in [0.1, 0.5, 0.9]:
        prior, lik, post, surprise = random_problem(rng, 40)
        q, trace = minimize_discrete_vfe(prior, lik, step=step, max_iter=2000)
        assert np.all(np.diff(trace) <= 1e-12), "F must never increase"
        assert np.allclose(q, post, atol=1e-10)
        assert np.isclose(trace[-1], surprise, atol=1e-10)


def test_full_step_is_one_shot_bayes():
    rng = np.random.default_rng(4)
    prior, lik, post, _ = random_problem(rng)
    q, trace = minimize_discrete_vfe(prior, lik, step=1.0)
    assert np.allclose(q, post) and len(trace) <= 3


def test_zero_prior_states_stay_zero_and_no_nans():
    """States the prior rules out (e.g. cells already eliminated) must stay at
    exactly zero, and near-certain beliefs must not produce NaN or inf."""
    prior = np.array([0.0, 0.5, 0.5 - 1e-300, 1e-300, 0.0])
    lik = np.array([1.0, 1e-200, 1.0, 1.0, 0.5])
    q, trace = minimize_discrete_vfe(prior, lik, step=0.5)
    assert q[0] == 0.0 and q[4] == 0.0
    assert np.all(np.isfinite(trace)) and np.isclose(q.sum(), 1.0)


def kalman(mu, P, innov, H, R):
    S = H @ P @ H.T + R
    K = P @ H.T @ np.linalg.inv(S)
    return mu + K @ innov, (np.eye(len(mu)) - K @ H) @ P, S


def random_gaussian_problem(rng, d=4, k=3):
    A = rng.normal(size=(d, d))
    P = A @ A.T + 0.5 * np.eye(d)
    B = rng.normal(size=(k, k))
    R = B @ B.T + 0.2 * np.eye(k)
    H = rng.normal(size=(k, d))
    mu = rng.normal(size=d)
    innov = rng.normal(size=k) * 2
    return mu, P, innov, H, R


def test_gaussian_F_equals_surprise_at_kalman_posterior():
    rng = np.random.default_rng(7)
    for _ in range(30):
        mu, P, innov, H, R = random_gaussian_problem(rng)
        m_post, P_post, S = kalman(mu, P, innov, H, R)
        F = gaussian_vfe(m_post, P_post, mu, P, innov, H, R)["F"]
        assert np.isclose(F, gaussian_surprise(innov, S), atol=1e-9)


def test_gaussian_F_bounds_surprise_for_other_gaussians():
    rng = np.random.default_rng(8)
    for _ in range(30):
        mu, P, innov, H, R = random_gaussian_problem(rng)
        m_post, P_post, S = kalman(mu, P, innov, H, R)
        surprise = gaussian_surprise(innov, S)
        m_q = m_post + rng.normal(size=4) * 0.3
        C = rng.normal(size=(4, 4)) * 0.3
        P_q = P_post + C @ C.T
        F = gaussian_vfe(m_q, P_q, mu, P, innov, H, R)["F"]
        assert F > surprise
        # gap equals KL to the exact posterior
        assert np.isclose(F - surprise, gaussian_kl(m_q, P_q, m_post, P_post), atol=1e-8)


def test_gaussian_F_matches_monte_carlo():
    rng = np.random.default_rng(9)
    mu, P, innov, H, R = random_gaussian_problem(rng, d=3, k=2)
    m_q, P_q = mu + 0.2, P * 0.5
    F = gaussian_vfe(m_q, P_q, mu, P, innov, H, R)["F"]
    s = rng.multivariate_normal(m_q, P_q, 400000)

    def logN(x, m, C):
        d = x - m
        _, ld = np.linalg.slogdet(C)
        return -0.5 * (x.shape[1] * np.log(2 * np.pi) + ld + np.einsum("ij,jk,ik->i", d, np.linalg.inv(C), d))

    z_pred = (s - mu) @ H.T                       # observation model around mu
    log_lik = logN(np.broadcast_to(innov, z_pred.shape), z_pred, R)
    mc = np.mean(logN(s, m_q, P_q) - logN(s, mu, P) - log_lik)
    assert abs(mc - F) < 0.01
