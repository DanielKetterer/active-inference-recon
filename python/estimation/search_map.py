"""N3: the search map, with reports attributed through the position belief
(mathematical_model.md sec. 4.4 and 5.2).

Each 3 km cell holds a categorical belief over K^2 + 1 states: "no target",
or "target in sub-cell j" (K x K sub-cells, 500 m at K = 6). The cell's
Bernoulli probability, the number the map shows, is the sum over sub-cells.
Cells are independent of each other (stated on the page). A cell holds at
most one target, which the generator guarantees.

Why sub-cells: the footprint (a 1 km disk) covers at most 9% of a cell, and
successive looks overlap. A plain Bernoulli per cell would treat every look
as a fresh, independent test of the whole cell and become far too sure a
swept cell is empty. With sub-cells, ground already seen is depleted and
ground not yet seen keeps its share.

A look reports detect/miss for the footprint the aircraft truly saw. The
agent knows only its belief N(m, P) over position. For each sub-cell,

    f_j = E_{s ~ N(m, P)} [ |disk(s) n sub-cell_j| / |sub-cell_j| ]

is the probability that a target in sub-cell j was in the footprint
(Gauss-Hermite over the belief, exact disk-square areas). Then

    P(detect | target in j) = f_j Pd + (1 - f_j) Pfa,   P(detect | none) = Pfa

Each cell is updated by Bayes over its states. The look's free energy is the
sum of the per-cell VFEs over the cells it touched. The update is exact, so
each cell's F equals its surprise -ln p(o).

U (sec. 11 aj) splits "target in j" into undetected and truly detected:
U_j = P(target in j, no true detection yet). A true detection needs the
target in the footprint (f_j) and detected (Pd); otherwise a detection is a
false alarm. So, with the same normaliser Z per cell:
    miss:    U_j <- U_j (1 - f_j Pd - (1 - f_j) Pfa) / Z   (as Q_j)
    detect:  U_j <- U_j (1 - f_j) Pfa / Z
U = Q until the first detection, and U <= Q always.

Written as pure functions of arrays plus a thin class, for the N6b port.
"""

import math

import numpy as np

from config import Config
from world.geometry import disk_rect_area


def gauss_hermite_2d(m, P, n):
    """Nodes and weights for E[g(s)], s ~ N(m, P), 2-D tensor rule."""
    x, w = np.polynomial.hermite_e.hermegauss(n)     # weight exp(-x^2 / 2)
    w = w / w.sum()
    X, Y = np.meshgrid(x, x, indexing="ij")
    W = np.outer(w, w).ravel()
    xi = np.column_stack([X.ravel(), Y.ravel()])
    if np.allclose(P, 0.0):
        return np.asarray(m, float)[None, :], np.array([1.0])
    L = np.linalg.cholesky(P + 1e-12 * np.eye(2))
    return np.asarray(m, float) + xi @ L.T, W


class SearchMap:
    def __init__(self, intel_prior, cell, cfg=None):
        self.cfg = cfg or Config()
        self.n = intel_prior.shape[0]
        self.K = self.cfg.search.sub_per_cell
        self.cell = float(cell)
        self.sub = self.cell / self.K
        K = self.K
        # Q[y_sub, x_sub]: P(target in this sub-cell); uniform within each cell
        self.Q = np.repeat(np.repeat(intel_prior / (K * K), K, axis=0), K, axis=1)
        self.U = self.Q.copy()          # P(target here and not yet truly detected), aj
        s = self.cfg.sensors
        self.pd, self.pfa, self.r = s.camera_pd, s.camera_pfa, s.camera_swath / 2

    # ------------------------------------------------------------- views
    def cell_probs(self):
        """(n, n) Bernoulli per cell, indexed [row, col] like the intel prior."""
        K = self.K
        return self.Q.reshape(self.n, K, self.n, K).sum(axis=(1, 3))

    def entropy(self):
        p = np.clip(self.cell_probs(), 1e-300, 1 - 1e-16)
        return float(-(p * np.log(p) + (1 - p) * np.log(1 - p)).sum())

    # -------------------------------------------------------- attribution
    def coverage(self, m, P):
        """Expected footprint coverage of each sub-cell, over the position
        belief N(m, P). Returns (r0, c0, f): f covers whole cells starting at
        cell row r0, col c0, shape (rows*K, cols*K).

        Two exact-in-the-limit routes, chosen by the belief's narrowest axis:
          narrow (sigma_min < 150 m): Gauss-Hermite over the aircraft
            position, with exact disk-square areas at each node;
          wide: a raster. The probability that the aircraft was within r of
            a point x is the Gaussian's mass convolved with the disk; f_j
            is its average over sub-cell j. FFT on a grid of spacing
            h ~ sigma_min / 3, with exact pixel-disk overlap areas.
        Gauss-Hermite alone fails once the belief is wider than the
        footprint: its nodes are spaced wider than the disk, so the
        expectation becomes a sum of a few discrete disks."""
        sc = self.cfg.search
        m = np.asarray(m, float)
        P = np.asarray(P, float)
        ev = np.linalg.eigvalsh(P) if P.any() else np.zeros(2)
        sig_max = math.sqrt(max(ev.max(), 0.0))
        sig_min = math.sqrt(max(ev.min(), 0.0))
        reach = self.r + sc.reach_sigmas * sig_max
        c0 = max(0, int((m[0] - reach) // self.cell))
        c1 = min(self.n - 1, int((m[0] + reach) // self.cell))
        r0 = max(0, int((m[1] - reach) // self.cell))
        r1 = min(self.n - 1, int((m[1] + reach) // self.cell))
        if c1 < c0 or r1 < r0:
            return r0, c0, np.zeros((0, 0))
        h = next((h for h in (250.0, 125.0, 100.0, 50.0)
                  if h <= sig_min / 3 and (self.sub / h).is_integer()), None)
        if h is None:
            f = self._coverage_gh(m, P, r0, r1, c0, c1)
        else:
            f = self._coverage_raster(m, P, r0, r1, c0, c1, h)
        return r0, c0, np.clip(f, 0.0, 1.0)

    def _coverage_gh(self, m, P, r0, r1, c0, c1):
        xs = np.arange(c0 * self.K, (c1 + 1) * self.K) * self.sub
        ys = np.arange(r0 * self.K, (r1 + 1) * self.K) * self.sub
        nodes, w = gauss_hermite_2d(m, P, self.cfg.search.gh_nodes)
        X0, Y0 = np.meshgrid(xs, ys)                      # [y, x]
        area = disk_rect_area(nodes[:, 0, None, None], nodes[:, 1, None, None], self.r,
                              X0[None], Y0[None], X0[None] + self.sub, Y0[None] + self.sub)
        return np.tensordot(w, area, axes=1) / (self.sub * self.sub)

    def _coverage_raster(self, m, P, r0, r1, c0, c1, h):
        from scipy.signal import fftconvolve
        per = int(round(self.sub / h))
        nx, ny = (c1 - c0 + 1) * self.K * per, (r1 - r0 + 1) * self.K * per
        x = c0 * self.cell + (np.arange(nx) + 0.5) * h
        y = r0 * self.cell + (np.arange(ny) + 0.5) * h
        X, Y = np.meshgrid(x, y)
        d = np.stack([X - m[0], Y - m[1]], axis=-1)
        Pi = np.linalg.inv(P)
        mass = np.exp(-0.5 * np.einsum("...i,ij,...j->...", d, Pi, d)) \
            * h * h / (2 * math.pi * math.sqrt(np.linalg.det(P)))
        k = int(math.ceil(self.r / h))
        o = (np.arange(-k, k + 1) - 0.5) * h
        OX0, OY0 = np.meshgrid(o, o)
        disk = disk_rect_area(0.0, 0.0, self.r, OX0, OY0, OX0 + h, OY0 + h) / (h * h)
        near = fftconvolve(mass, disk, mode="same")         # P(aircraft within r of x)
        return near.reshape(ny // per, per, nx // per, per).mean(axis=(1, 3))

    # ------------------------------------------------------------ update
    def _blocks(self, r0, c0, f):
        K = self.K
        nr, nc = f.shape[0] // K, f.shape[1] // K
        sl = (slice(r0 * K, (r0 + nr) * K), slice(c0 * K, (c0 + nc) * K))
        prior = self.Q[sl].reshape(nr, K, nc, K)
        return sl, nr, nc, prior, f.reshape(nr, K, nc, K)

    def update(self, detect, m, P, tol=1e-12):
        """Bayes update for one look. Returns the free-energy record summed
        over touched cells, plus per-cell detail."""
        r0, c0, f = self.coverage(m, P)
        if f.size == 0:
            return {"F": 0.0, "surprise": 0.0, "complexity": 0.0, "accuracy": 0.0,
                    "cells": [], "detect": bool(detect)}
        sl, nr, nc, prior, fb = self._blocks(r0, c0, f)
        l1 = fb * self.pd + (1 - fb) * self.pfa
        L = l1 if detect else 1.0 - l1
        L_abs = self.pfa if detect else 1.0 - self.pfa
        p_cell = prior.sum(axis=(1, 3))
        absent = 1.0 - p_cell
        Z = absent * L_abs + (prior * L).sum(axis=(1, 3))
        post = prior * L / Z[:, None, :, None]
        post_abs = absent * L_abs / Z
        touched = fb.max(axis=(1, 3)) > tol
        # per-cell VFE at the exact posterior
        with np.errstate(divide="ignore", invalid="ignore"):
            kl_sub = np.where(post > 0, post * np.log(L / Z[:, None, :, None]), 0.0).sum(axis=(1, 3))
            kl = kl_sub + np.where(post_abs > 0, post_abs * np.log(L_abs / Z), 0.0)
            acc = (np.where(post > 0, post * np.log(L), 0.0).sum(axis=(1, 3))
                   + np.where(post_abs > 0, post_abs * math.log(L_abs), 0.0))
        surprise = -np.log(Z)
        new = self.Q.copy()
        blk = new[sl].reshape(nr, self.K, nc, self.K)
        blk[touched[:, None, :, None].repeat(self.K, 1).repeat(self.K, 3)] = \
            post[touched[:, None, :, None].repeat(self.K, 1).repeat(self.K, 3)]
        new[sl] = blk.reshape(nr * self.K, nc * self.K)
        self.Q = new
        # undetected mass (sec. 11 aj): only the false-alarm branch keeps a
        # target undetected through a detection
        mask = touched[:, None, :, None].repeat(self.K, 1).repeat(self.K, 3)
        Lu = (1 - fb) * self.pfa if detect else 1.0 - l1
        Ub = self.U[sl].reshape(nr, self.K, nc, self.K)
        Upost = np.minimum(Ub * Lu / Z[:, None, :, None], post)
        newU = self.U.copy()
        ublk = newU[sl].reshape(nr, self.K, nc, self.K)
        ublk[mask] = Upost[mask]
        newU[sl] = ublk.reshape(nr * self.K, nc * self.K)
        self.U = newU
        rows, cols = np.nonzero(touched)
        cells = [{"cell": (int(c0 + c), int(r0 + r)), "prior": float(p_cell[r, c]),
                  "post": float(1.0 - post_abs[r, c]), "F": float(kl[r, c] - acc[r, c]),
                  "surprise": float(surprise[r, c]), "complexity": float(kl[r, c]),
                  "accuracy": float(acc[r, c])} for r, c in zip(rows, cols)]
        return {"F": float((kl - acc)[touched].sum()), "surprise": float(surprise[touched].sum()),
                "complexity": float(kl[touched].sum()), "accuracy": float(acc[touched].sum()),
                "cells": cells, "detect": bool(detect)}

    # ------------------------------------------------- expected information
    def expected_information(self, m, P):
        """Mutual information between a look's report and the touched cells'
        states, summed over cells (the independence approximation), in nats.
        This is IG_search for one look (model sec. 6)."""
        r0, c0, f = self.coverage(m, P)
        if f.size == 0:
            return 0.0
        _, nr, nc, prior, fb = self._blocks(r0, c0, f)
        l1 = fb * self.pd + (1 - fb) * self.pfa
        absent = 1.0 - prior.sum(axis=(1, 3))
        p1 = absent * self.pfa + (prior * l1).sum(axis=(1, 3))

        def h(p):
            p = np.clip(p, 1e-300, 1 - 1e-16)
            return -(p * np.log(p) + (1 - p) * np.log1p(-p))
        cond = absent * h(np.full_like(absent, self.pfa)) + (prior * h(l1)).sum(axis=(1, 3))
        return float((h(p1) - cond)[fb.max(axis=(1, 3)) > 1e-12].sum())
