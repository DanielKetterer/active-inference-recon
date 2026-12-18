"""N1 acceptance: Dryden turbulence matches the specification's transfer
functions within 10% over the band of interest."""

import math

import numpy as np
import pytest
from scipy import signal

from config import Config, turbulence_sigma
from world.wind import DrydenTurbulence, dryden_psd, dryden_ss, discretize, Wind

DT = 0.1


def band_ratios(y, sigma, L, V, axis, nper=2 ** 15, bands=20):
    f, S = signal.welch(y, fs=1 / DT, nperseg=nper)      # one-sided, per Hz
    w0 = V / L
    lo, hi = 0.1 * w0 / (2 * math.pi), 10 * w0 / (2 * math.pi)
    theory = 2 * math.pi * dryden_psd(sigma, L, V, axis, 2 * math.pi * f)
    edges = np.geomspace(lo, hi, bands + 1)
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = (f >= a) & (f < b)
        out.append(S[sel].mean() / theory[sel].mean())
    return np.array(out)


@pytest.mark.parametrize("intensity", ["light", "moderate"])
def test_dryden_spectra_match_the_transfer_functions(intensity):
    cfg = Config()
    tb = DrydenTurbulence(cfg, intensity, dt=DT, rng=np.random.default_rng(7))
    y = tb.series(2 ** 23)
    for j, ax in enumerate(("u", "v")):
        r = band_ratios(y[:, j], tb.sigma, tb.L, tb.V, ax)
        assert np.all(np.abs(r - 1) < 0.10), (ax, np.round(r, 3))


def test_wrong_scale_length_fails_the_spectrum_check():
    """The check can fail: a series built with L/2 does not pass against L."""
    cfg = Config()
    tb = DrydenTurbulence(cfg, "light", dt=DT, rng=np.random.default_rng(8))
    y = tb.series(2 ** 21)[:, 0]
    r = band_ratios(y, tb.sigma, tb.L / 2, tb.V, "u", nper=2 ** 13)
    assert np.any(np.abs(r - 1) > 0.10)


def test_variance_is_sigma_squared():
    tb = DrydenTurbulence(Config(), "moderate", dt=DT, rng=np.random.default_rng(3))
    y = tb.series(2 ** 22)
    assert np.var(y[:, 0]) == pytest.approx(tb.sigma ** 2, rel=0.05)
    assert np.var(y[:, 1]) == pytest.approx(tb.sigma ** 2, rel=0.05)


def test_stepwise_and_vectorized_generators_have_the_same_statistics():
    cfg = Config()
    a = DrydenTurbulence(cfg, "light", dt=DT, rng=np.random.default_rng(11))
    b = DrydenTurbulence(cfg, "light", dt=DT, rng=np.random.default_rng(12))
    ya = np.array([a.step() for _ in range(200000)])
    yb = b.series(200000)
    lag = int(round(a.L / a.V / DT))
    for j in range(2):
        assert np.std(ya[:, j]) == pytest.approx(np.std(yb[:, j]), rel=0.06)
        ca = np.corrcoef(ya[:-lag, j], ya[lag:, j])[0, 1]
        cb = np.corrcoef(yb[:-lag, j], yb[lag:, j])[0, 1]
        assert ca == pytest.approx(cb, abs=0.04)


def test_steady_wind_is_returned_without_turbulence():
    w = Wind([3.0, -4.0])
    assert np.allclose(w.at(1.0), [3.0, -4.0])
