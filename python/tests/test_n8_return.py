"""Ruling co: Return must reach the base in strong wind. With ruling al's
run-out of 2 turn radii, a return from close in, heading into the wind, could
drift past the base, run out again, and circle until the tank was dry
(hypotheses.md, "A second defect")."""

import math

import numpy as np
import pytest

from aircraft.guidance3dof import Guidance3DOF
from config import Config, n8_config, release1_config
from experiments.n8_pilot import mission_scenario
from mission.guidance import (LANDMARK, N_PRIM, RETURN, MapCtx, PlanState, Primitive, _lib, plan_path,
                              plan_path_fast)

G0 = 9.80665
WINDS = (0.0, 10.0, 20.0, 25.0)


class Base:
    """A map with nothing on it but the base, at the origin."""

    def __init__(self, cfg):
        self.cfg, self.base = cfg, np.zeros(2)


def home_time(ctx, x, y, psi, wind, phi=0.0, dt=0.25, limit=900.0):
    """Seconds until Return arrives, flown with roll lag in a steady wind from the west."""
    cfg = ctx.cfg
    V, ease = cfg.airframe.v_cruise, 1 - math.exp(-dt / cfg.limits.tau_phi)
    p, t = Primitive(RETURN, ctx, x, y, psi), 0.0
    while t < limit:
        bank, _, done = p.command(x, y, psi)
        if done:
            return t
        x += (V * math.cos(psi) + wind) * dt
        y += V * math.sin(psi) * dt
        psi = math.atan2(math.sin(psi + G0 * math.tan(phi) / V * dt), math.cos(psi + G0 * math.tan(phi) / V * dt))
        phi += (bank - phi) * ease
        t += dt
    return limit


def close_starts(n=3000, seed=7):
    """Not the draws the 2.5 was chosen on (seed 1)."""
    rng = np.random.default_rng(seed)
    d, b, h = rng.uniform(500, 5000, n), rng.uniform(-math.pi, math.pi, n), rng.uniform(-math.pi, math.pi, n)
    return list(zip(d * np.cos(b), d * np.sin(b), h))


@pytest.mark.parametrize("wind", WINDS)
def test_returns_from_close_in_do_not_circle(wind):
    t = np.array([home_time(Base(Config()), *s, wind) for s in close_starts()])
    assert np.mean(t > 300) <= 0.005 and np.mean(t >= 900) == 0.0
    old = np.array([home_time(Base(n8_config()), *s, wind) for s in close_starts()])
    if wind == 25.0:
        assert np.mean(old > 300) > 0.015                    # the defect, on the planner that had it
    assert t.mean() < old.mean() + 12.0                      # and it costs seconds, not minutes


@pytest.mark.parametrize("deg", range(160, 201, 5))
@pytest.mark.parametrize("bank", (-0.5, 0.0, 0.5))
def test_the_start_that_circled(deg, bank):
    """N5's seed 7: 3 km south of the base, flying into a 20 m/s wind."""
    assert home_time(Base(Config()), 370.0, -2990.0, math.radians(deg), 20.0, bank) < 200.0


def test_the_planner_expects_what_is_flown_and_only_return_changed():
    assert _lib() is not None
    new, old = Config(), n8_config()
    assert old.mission.return_runout == release1_config().mission.return_runout == 2.0 < new.mission.return_runout
    known, rng, moved = mission_scenario(1015, new).known(), np.random.default_rng(3), 0
    a, b, g3 = MapCtx(known, new), MapCtx(known, old), Guidance3DOF(new)
    for _ in range(60):
        d, q = rng.uniform(500, 5000), rng.uniform(-math.pi, math.pi)
        at = np.clip(a.base + d * np.array([math.cos(q), math.sin(q)]), 500.0, 59500.0)
        st = PlanState(at[0], at[1], rng.uniform(-math.pi, math.pi), 0.0, 100.0, 0.0)
        for k in range(N_PRIM):
            args = ((3.3, -19.7), 103.0, 0.0)
            c, was = plan_path_fast(k, st, a, *args, g3, 4760.0), plan_path_fast(k, st, b, *args, g3, 4760.0)
            assert c.feasible == was.feasible
            if not c.feasible:
                continue
            if k == RETURN:
                py = plan_path(k, st, a, *args, g3.fuel_flow, 4760.0)
                assert c.duration == pytest.approx(py.duration, abs=1e-9)
                assert (c.end.x, c.end.y, c.end.fuel) == pytest.approx((py.end.x, py.end.y, py.end.fuel), abs=1e-6)
                moved += c.duration != was.duration
            else:
                assert c.xs == was.xs and c.ys == was.ys, k
    assert moved > 10 and LANDMARK != RETURN
