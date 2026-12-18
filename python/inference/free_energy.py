"""Variational free energy, carried over from the maze project (M3) unchanged;
Bernoulli and IMM forms are added in N3 and N8.

    F[q] = E_q[ln q(s) - ln p(o, s)]
         = KL[q(s) || p(s)] - E_q[ln p(o | s)]        complexity - accuracy
         = KL[q(s) || p(s | o)] - ln p(o)             divergence - log evidence

So F >= -ln p(o), with equality exactly when q is the true posterior.
Perception is the minimization of F over q.

Sign convention: F is reported in nats and is "lower is better". The value
-ln p(o) is called surprise. When q is exact, F equals surprise.
"""

import numpy as np

_TINY = 1e-300


def _xlogy(x, y):
    """x * ln y with the convention 0 * ln 0 = 0 (and 0 * ln y = 0 for any y)."""
    x = np.asarray(x, float)
    out = np.zeros_like(x)
    nz = x > 0
    out[nz] = x[nz] * np.log(np.maximum(y[nz], _TINY))
    return out


def logsumexp(a):
    m = np.max(a)
    if not np.isfinite(m):
        return m
    return m + np.log(np.exp(a - m).sum())


# ------------------------------------------------------------------ discrete
def discrete_vfe(q, prior, likelihood):
    """F, complexity and accuracy for a categorical q.

    q, prior   : (n,) distributions over states
    likelihood : (n,) p(o | s) for the observation actually received
    Returns dict with F, complexity, accuracy, and (for reference) surprise.
    """
    q = np.asarray(q, float)
    complexity = float(_xlogy(q, q).sum() - _xlogy(q, prior).sum())   # KL[q || prior]
    accuracy = float(_xlogy(q, likelihood).sum())                      # E_q ln p(o|s)
    log_joint = np.log(np.maximum(prior, _TINY)) + np.log(np.maximum(likelihood, _TINY))
    surprise = -logsumexp(np.where(prior > 0, log_joint, -np.inf))
    return {"F": complexity - accuracy, "complexity": complexity,
            "accuracy": accuracy, "surprise": surprise}


def minimize_discrete_vfe(prior, likelihood, q0=None, step=0.5, tol=1e-12, max_iter=200):
    """Belief update as free-energy descent.

    Each iteration moves ln q a fraction `step` of the way toward the target
    ln prior + ln likelihood (the log posterior, up to a constant):

        ln q_{k+1} = (1 - step) ln q_k + step (ln p(s) + ln p(o|s)) - ln Z

    The gap between the two is a (log-space) prediction error, so this is a
    damped predictive-coding style update. F decreases at every iteration and
    the fixed point is the exact Bayesian posterior; step = 1 jumps there in
    one move. q0 defaults to the prior (the belief before the observation).

    Returns (q, trace) where trace is the list of F values, starting at q0.
    """
    prior = np.asarray(prior, float)
    lik = np.asarray(likelihood, float)
    support = prior > 0
    target = np.full(prior.shape, -np.inf)
    target[support] = np.log(prior[support]) + np.log(np.maximum(lik[support], _TINY))
    q = prior.copy() if q0 is None else np.asarray(q0, float)
    logq = np.full(q.shape, -np.inf)
    logq[q > 0] = np.log(q[q > 0])
    trace = [discrete_vfe(q, prior, lik)["F"]]
    for _ in range(max_iter):
        cur = np.where(np.isfinite(logq[support]), logq[support], target[support])
        new = np.full(prior.shape, -np.inf)
        new[support] = (1 - step) * cur + step * target[support]
        new -= logsumexp(new)
        change = np.max(np.abs(new[support] - cur))
        logq = new
        q = np.exp(logq)
        trace.append(discrete_vfe(q, prior, lik)["F"])
        if change < tol:
            break
    return q, trace


# ---------------------------------------------------------------- Gaussian
def gaussian_kl(mu_q, S_q, mu_p, S_p):
    """KL[N(mu_q, S_q) || N(mu_p, S_p)]."""
    d = len(mu_q)
    Sp_inv = np.linalg.inv(S_p)
    diff = mu_p - mu_q
    _, ld_p = np.linalg.slogdet(S_p)
    _, ld_q = np.linalg.slogdet(S_q)
    return 0.5 * (np.trace(Sp_inv @ S_q) + diff @ Sp_inv @ diff - d + ld_p - ld_q)


def gaussian_vfe(mu_q, S_q, mu_p, S_p, innov_at_prior, H, R):
    """F for a Gaussian q under a linear(ized) Gaussian observation model.

    The model, linearized at the prior mean mu_p:
        z = h(mu_p) + H (s - mu_p) + noise,   noise ~ N(0, R)
    `innov_at_prior` is z - h(mu_p) (angles already wrapped).

        accuracy   = E_q ln N(z; h(mu_p) + H (s - mu_p), R)
        complexity = KL[q || N(mu_p, S_p)]
    At the Kalman posterior, F equals -ln N(innov; 0, H S_p H^T + R).
    """
    H = np.atleast_2d(H)
    R = np.atleast_2d(R)
    k = R.shape[0]
    r = np.atleast_1d(innov_at_prior) - H @ (mu_q - mu_p)      # residual at q's mean
    R_inv = np.linalg.inv(R)
    _, ld_R = np.linalg.slogdet(R)
    accuracy = -0.5 * (k * np.log(2 * np.pi) + ld_R + r @ R_inv @ r + np.trace(R_inv @ H @ S_q @ H.T))
    complexity = gaussian_kl(mu_q, S_q, mu_p, S_p)
    return {"F": float(complexity - accuracy), "complexity": float(complexity),
            "accuracy": float(accuracy)}


def gaussian_surprise(innov, S):
    """-ln N(innov; 0, S): the surprise of an observation under the prior
    predictive. Equals F at the exact (Kalman) posterior."""
    innov = np.atleast_1d(innov)
    S = np.atleast_2d(S)
    _, ld = np.linalg.slogdet(S)
    return float(0.5 * (len(innov) * np.log(2 * np.pi) + ld + innov @ np.linalg.solve(S, innov)))
