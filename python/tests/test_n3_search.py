"""N3 acceptance: the search map (model sec. 4.4, 5.2)."""

import math

import numpy as np
import pytest

from config import Config
from estimation.search_map import SearchMap, gauss_hermite_2d
from inference.free_energy import discrete_vfe
from world.geometry import disk_rect_area

CELL = 3000.0
CENTER = np.array([31500.0, 40500.0])          # cell (10, 13)


def fresh(p=0.05):
    return SearchMap(np.full((20, 20), p), CELL)


# ---------------------------------------------------------------- geometry
def test_disk_rect_area_closed_cases():
    r = 500.0
    assert disk_rect_area(0, 0, r, -1e4, -1e4, 1e4, 1e4) == pytest.approx(math.pi * r * r)
    assert disk_rect_area(0, 0, r, -100, -100, 100, 100) == pytest.approx(4e4)
    assert disk_rect_area(0, 0, r, 0, -1e4, 1e4, 1e4) == pytest.approx(math.pi * r * r / 2)
    d = 200.0                                    # circular segment above y = d
    seg = r * r * math.acos(d / r) - d * math.sqrt(r * r - d * d)
    assert disk_rect_area(0, 0, r, -1e4, d, 1e4, 1e4) == pytest.approx(seg, rel=1e-12)
    assert disk_rect_area(0, 0, r, 600, 600, 900, 900) == 0.0


def test_disk_rect_area_matches_monte_carlo():
    r = 500.0
    rng = np.random.default_rng(0)
    p = rng.uniform(-r, r, (2_000_000, 2))
    p = p[(p ** 2).sum(1) <= r * r]
    for x0, y0, x1, y1 in [(100, -300, 600, 250), (-480, -480, -200, 400), (-50, 20, 30, 480)]:
        mc = np.mean((p[:, 0] >= x0) & (p[:, 0] <= x1) & (p[:, 1] >= y0) & (p[:, 1] <= y1))
        assert disk_rect_area(0, 0, r, x0, y0, x1, y1) / (math.pi * r * r) == pytest.approx(mc, abs=1e-3)


# -------------------------------------------------- zero position uncertainty
@pytest.mark.parametrize("detect", [True, False])
def test_zero_uncertainty_matches_hand_computed_bayes(detect):
    cfg = Config()
    s = cfg.sensors
    sm = fresh()
    K, sub = sm.K, CELL / sm.K
    pos = CENTER + np.array([400.0, -700.0])          # off-center: partial sub-cells
    rec = sm.update(detect, pos, np.zeros((2, 2)))
    # by hand, cell (10, 13): uniform prior over its 36 sub-cells
    p0 = 0.05
    num = 0.0
    for j in range(K):
        for i in range(K):
            x0, y0 = 10 * CELL + i * sub, 13 * CELL + j * sub
            f = disk_rect_area(pos[0], pos[1], s.camera_swath / 2, x0, y0, x0 + sub, y0 + sub) / sub ** 2
            l1 = f * s.camera_pd + (1 - f) * s.camera_pfa
            num += p0 / (K * K) * (l1 if detect else 1 - l1)
    la = s.camera_pfa if detect else 1 - s.camera_pfa
    p_hand = num / (num + (1 - p0) * la)
    assert sm.cell_probs()[13, 10] == pytest.approx(p_hand, rel=1e-12)
    assert [c["cell"] for c in rec["cells"]] == [(10, 13)]
    # untouched cells keep their prior exactly
    other = np.ones((20, 20), bool)
    other[13, 10] = False
    assert np.allclose(sm.cell_probs()[other], 0.05, rtol=1e-13, atol=0)


# ------------------------------------------------------- with uncertainty
def mc_coverage(sm, m, P, n=2 ** 14, seed=0):
    """Monte Carlo over positions, quasi-random (scrambled Sobol through the
    normal inverse CDF) so its own error sits well below the 1% tolerance."""
    from scipy.stats import qmc, norm
    u = qmc.Sobol(2, scramble=True, seed=seed).random(n)
    s = np.asarray(m) + norm.ppf(u) @ np.linalg.cholesky(P).T
    r0, c0, f = sm.coverage(m, P)
    rows, cols = f.shape
    ys = (np.arange(rows) + r0 * sm.K) * sm.sub
    xs = (np.arange(cols) + c0 * sm.K) * sm.sub
    X0, Y0 = np.meshgrid(xs, ys)
    acc = np.zeros_like(f)
    for chunk in np.array_split(s, 50):
        a = disk_rect_area(chunk[:, 0, None, None], chunk[:, 1, None, None], sm.r,
                           X0[None], Y0[None], X0[None] + sm.sub, Y0[None] + sm.sub)
        acc += a.sum(0)
    return f, acc / n / sm.sub ** 2


@pytest.mark.parametrize("P", [np.diag([300.0 ** 2, 300.0 ** 2]),
                               np.diag([1500.0 ** 2, 1500.0 ** 2]),
                               np.array([[1200.0 ** 2, 0.8 * 1200 * 400], [0.8 * 1200 * 400, 400.0 ** 2]])],
                         ids=["300m", "1500m", "skewed"])
def test_attribution_matches_monte_carlo_over_positions_within_1_percent(P):
    sm = fresh()
    f_gh, f_mc = mc_coverage(sm, CENTER, P)
    assert np.abs(f_gh - f_mc).max() <= 0.01 * f_mc.max()
    # and the resulting cell posteriors agree within 1%
    a, b = fresh(), fresh()
    a.update(True, CENTER, P)
    b.Q = b.Q.copy()
    _, nr, nc, prior, _ = b._blocks(*b.coverage(CENTER, P))
    r0, c0, _ = b.coverage(CENTER, P)
    K = b.K
    l1 = f_mc * b.pd + (1 - f_mc) * b.pfa
    blk = prior * l1.reshape(nr, K, nc, K)
    absent = 1 - prior.sum(axis=(1, 3))
    post_mc = blk.sum(axis=(1, 3)) / (absent * b.pfa + blk.sum(axis=(1, 3)))
    post_gh = a.cell_probs()[r0:r0 + nr, c0:c0 + nc]
    assert np.allclose(post_gh, post_mc, rtol=0.01)


def test_wider_ellipse_spreads_a_detection_and_total_information_falls():
    n_cells, info, peak = [], [], []
    for sd in (0.0, 300.0, 800.0, 1500.0, 2500.0):
        sm = fresh()
        rec = sm.update(True, CENTER, np.eye(2) * sd ** 2)
        n_cells.append(len(rec["cells"]))
        info.append(rec["complexity"])            # sum of KL[posterior || prior]
        peak.append(sm.cell_probs().max())
    assert all(np.diff(n_cells) >= 0) and n_cells[-1] > n_cells[0]
    assert all(np.diff(info) < 0)
    assert all(np.diff(peak) <= 1e-12)


# ------------------------------------------------------------ free energy
@pytest.mark.parametrize("detect", [True, False])
def test_summed_vfe_equals_summed_surprise_at_the_exact_posterior(detect):
    sm = fresh(0.1)
    rec = sm.update(detect, CENTER, np.diag([900.0 ** 2, 500.0 ** 2]))
    assert len(rec["cells"]) > 1
    assert rec["F"] == pytest.approx(rec["surprise"], abs=1e-10)
    for c in rec["cells"]:
        assert c["F"] == pytest.approx(c["surprise"], abs=1e-12)
        assert c["complexity"] >= -1e-15


def test_per_cell_vfe_agrees_with_the_carried_over_module_and_bounds_surprise():
    """Cross-check one cell against inference.free_energy.discrete_vfe, and
    show F > surprise for a belief that is not the exact posterior."""
    sm = fresh(0.1)
    m, P = CENTER, np.diag([400.0 ** 2, 400.0 ** 2])
    r0, c0, f = sm.coverage(m, P)
    _, nr, nc, prior, fb = sm._blocks(r0, c0, f)
    r, c = 13 - r0, 10 - c0
    pri = np.r_[1 - prior[r, :, c, :].sum(), prior[r, :, c, :].ravel()]
    lik = np.r_[sm.pfa, (fb[r, :, c, :] * sm.pd + (1 - fb[r, :, c, :]) * sm.pfa).ravel()]
    rec = sm.update(True, m, P)
    cell = next(x for x in rec["cells"] if x["cell"] == (10, 13))
    post = pri * lik / (pri * lik).sum()
    ref = discrete_vfe(post, pri, lik)
    assert cell["F"] == pytest.approx(ref["F"], abs=1e-12)
    assert cell["complexity"] == pytest.approx(ref["complexity"], abs=1e-12)
    wrong = 0.7 * post + 0.3 * pri
    assert discrete_vfe(wrong, pri, lik)["F"] > ref["surprise"] + 1e-6


def test_expected_information_is_the_expected_kl_over_outcomes():
    """I(o; cells) = sum_o p(o) KL[posterior_o || prior], cell by cell."""
    m, P = CENTER + 300, np.diag([700.0 ** 2, 400.0 ** 2])
    ei = fresh(0.08).expected_information(m, P)
    a, b = fresh(0.08), fresh(0.08)
    ra, rb = a.update(True, m, P), b.update(False, m, P)
    p_det = {c["cell"]: math.exp(-c["surprise"]) for c in ra["cells"]}
    total = 0.0
    for ca, cb in zip(ra["cells"], rb["cells"]):
        pd = p_det[ca["cell"]]
        total += pd * ca["complexity"] + (1 - pd) * cb["complexity"]
    assert ei == pytest.approx(total, rel=1e-9)


# --------------------------------------------------- the reason for sub-cells
def test_repeated_looks_at_the_same_ground_do_not_empty_the_whole_cell():
    """Fifty misses at one fixed footprint deplete the ground it covers but
    not the rest of the cell. A per-cell Bernoulli fed the same looks drives
    the cell toward zero."""
    sm = fresh(0.3)
    pd, pfa = sm.pd, sm.pfa
    covered = math.pi * sm.r ** 2 / CELL ** 2            # footprint inside one cell
    p_naive = 0.3
    for _ in range(50):
        sm.update(False, CENTER, np.zeros((2, 2)))
        l1 = covered * pd + (1 - covered) * pfa
        p_naive = p_naive * (1 - l1) / (p_naive * (1 - l1) + (1 - p_naive) * (1 - pfa))
    p = sm.cell_probs()[13, 10]
    floor = 0.3 * (1 - covered) / (0.3 * (1 - covered) + 0.7)   # covered ground ruled out
    assert p == pytest.approx(floor, rel=0.02)
    assert p_naive < 0.05 < p
