"""Rulings z (time cost) and aa (habit prior), Dec 18 2026, before N5.

z: a fuel shadow price and a timeliness cost replace the assumed constant
   (model sec. 6 and 11 z). 'constant' reproduces N4.
aa: a habit prior over policies, q(pi) ~ E(pi) exp(-gamma G(pi)), with ln E =
   commit_bonus for plans that begin with the previous plan's next primitive
   (sec. 11 aa). commit_bonus = 0 reproduces N4."""

import dataclasses
import math

import numpy as np
import pytest

from config import Config, hazard_price
from mission import search_terms as ST
from mission.agent import MissionAgent
from mission.guidance import MapCtx, RETURN, SWEEP, ORBIT, N_PRIM
from mission.planner import (Planner, G_of, select, habit_prior, chosen_plan, MODES, TERMS)
from estimation.search_map import SearchMap
from world.scenario import fixture, generate


def _cfg(**mission):
    cfg = Config()
    return dataclasses.replace(cfg, mission=dataclasses.replace(cfg.mission, **mission))


def _planner(cfg, name="calibrate_edge"):
    sc = fixture(name, cfg)
    known = sc.known()
    ctx = MapCtx(known, cfg)
    sm = SearchMap(known["intel_prior"], known["cell"], cfg)
    return sc, Planner(ctx, ST.SearchTerms(sm, cfg), cfg)


@pytest.fixture(scope="module")
def setup():
    cfg = Config()
    sc, pl = _planner(cfg)
    values = pl._cell_values(np.diag([25.0, 25.0]))
    return cfg, sc, pl, values


def _rates(pl, values, cfg, fuel, pos=None, wind=(0.0, 0.0)):
    sc_base = pl.ctx.base
    x, y = pos if pos is not None else (sc_base[0], sc_base[1])
    return pl.rates(values, x, y, fuel, wind, cfg.airframe.v_cruise, cfg.airframe.mass_mtow)


# ------------------------------------------------------------------- z
def test_rates_follow_their_definition(setup):
    """Recomputed by hand: N affordable sweeps, the N-th value per sweep time,
    the stake, and ln 2 / tau of it."""
    cfg, sc, pl, values = setup
    r = _rates(pl, values, cfg, fuel=100.0)
    ctx = pl.ctx
    ff = r["full"]["ff"]
    left = ctx.budget - 100.0 - cfg.mission.fuel_reserve * ctx.budget   # at base: no trip home
    n = left / ff / cfg.scenario.cell_sweep_time - cfg.mission.return_margin_sweeps
    for k in MODES:
        v = np.sort(np.maximum(values[k].ravel(), 0))[::-1]
        w, f = int(n), n - int(n)
        assert r[k]["n_affordable"] == pytest.approx(n)
        assert r[k]["shadow"] == pytest.approx(v[w] / cfg.scenario.cell_sweep_time)
        assert r[k]["stake"] == pytest.approx(v[:w].sum() + f * v[w])
        assert r[k]["timely"] == pytest.approx(
            math.log(2) / cfg.mission.timeliness_half_life * r[k]["stake"])
    # at launch about a quarter of the cells are affordable (coverage_fraction)
    assert 0.2 * 400 < r["full"]["n_affordable"] <= 0.25 * 400 + 1


def test_shadow_price_rises_and_stake_falls_as_fuel_runs_down():
    """On a generated map (graded prior). The fixtures' prior has two values
    only (3 hot cells, 397 equal), so there the price is flat until the hot
    cells are all that is left (a property of the fixtures, noted in
    milestone_notes)."""
    from world.scenario import generate
    cfg = Config()
    sc = generate(3, cfg)
    known = sc.known()
    ctx = MapCtx(known, cfg)
    pl = Planner(ctx, ST.SearchTerms(SearchMap(known["intel_prior"], known["cell"], cfg), cfg),
                 cfg)
    values = pl._cell_values(np.diag([25.0, 25.0]))
    budget = pl.ctx.budget
    fr = (0.0, 0.3, 0.6, 0.85, 0.89, 0.9)
    rs = [_rates(pl, values, cfg, fuel=f * budget)["full"] for f in fr]
    sh = [r["shadow"] for r in rs[:-1]]
    st = [r["stake"] for r in rs]
    assert all(a <= b for a, b in zip(sh, sh[1:])) and sh[-1] > 1.5 * sh[0]
    assert all(a > b for a, b in zip(st[:-1], st[1:-1]))
    # continuous to the end: a fraction of a sweep left still has a price
    assert 0 < rs[-2]["n_affordable"] < 1 and rs[-2]["shadow"] > 0
    assert 0 < rs[-2]["stake"] < values["full"].max()
    empty = _rates(pl, values, cfg, fuel=0.95 * budget)["full"]
    assert empty["n_affordable"] == 0 and empty["shadow"] == 0.0 and empty["stake"] == 0.0


def test_headwind_home_raises_the_shadow_price(setup):
    """Far from base, a wind blowing from base shrinks the affordable time."""
    cfg, sc, pl, values = setup
    base = pl.ctx.base
    far = (base[0], base[1] + 40_000.0)                  # 40 km north of base
    calm = _rates(pl, values, cfg, 0.4 * pl.ctx.budget, far)["full"]
    head = _rates(pl, values, cfg, 0.4 * pl.ctx.budget, far, wind=(0.0, 25.0))["full"]
    assert head["n_affordable"] < calm["n_affordable"]
    assert head["shadow"] >= calm["shadow"] and head["stake"] < calm["stake"]


def test_timeliness_off_and_constant_mode():
    cfg = _cfg(timeliness=False)
    _, pl = _planner(cfg)
    values = pl._cell_values(np.diag([25.0, 25.0]))
    r = _rates(pl, values, cfg, 100.0)
    assert all(r[k]["timely"] == 0.0 for k in MODES) and r["full"]["shadow"] > 0
    cfg = _cfg(time_cost="constant")
    _, pl = _planner(cfg)
    r = _rates(pl, values, cfg, 100.0)
    assert all(r[k]["timely"] == 0.0 and r[k]["shadow"] == 0.0 for k in MODES)


@pytest.fixture(scope="module")
def two_evals():
    """The same decision scored under 'derived' and 'constant'."""
    out = {}
    for tc in ("derived", "constant"):
        cfg = _cfg(time_cost=tc)
        sc, pl = _planner(cfg)
        b = pl.ctx.base + np.array([0.0, 6000.0])
        m = np.zeros(8)
        m[:2] = b
        P = np.diag([400.0, 400.0, 1.0, 1.0, (2 * math.pi / 180) ** 2, 0.02 ** 2, 1.0, 1.0])
        out[tc] = (cfg, pl.evaluate(m, P, b[0], b[1], math.pi / 2, 0.0, 50.0))
    return out


def test_constant_mode_reproduces_n4_terms(two_evals):
    cfg, r = two_evals["constant"]
    for k in MODES:
        T = r["terms"][k]
        assert np.all(T["c_shadow"] == 0) and np.all(T["c_timely"] == 0)
        for i, seq in enumerate(r["paths"]):
            dur = sum(s.duration for s in seq)
            assert T["c_time"][i] == pytest.approx(cfg.mission.cost_time_per_min * dur / 60)
    # everything not about time is the same under both settings
    _, rd = two_evals["derived"]
    assert rd["plans"] == r["plans"]
    for k in MODES:
        for t in ("ig_nav", "ig_search", "u_confirm", "u_detect", "c_fuel"):
            assert np.array_equal(rd["terms"][k][t], r["terms"][k][t]), (k, t)
        # the constant mode has no stake, so threats cost N4's flat price (ruling be)
        assert r["rates"][k]["stake"] == 0.0
        assert hazard_price(cfg, "threat_per_min") == cfg.mission.cost_threat_per_min
        scale = hazard_price(cfg, "threat_per_min", rd["rates"][k]["stake"]) \
            / cfg.mission.cost_threat_per_min
        assert np.allclose(rd["terms"][k]["c_threat"], scale * r["terms"][k]["c_threat"], rtol=1e-12)


def test_return_is_not_charged_for_time(two_evals):
    _, r = two_evals["derived"]
    i = r["plans"].index((RETURN,))
    for k in MODES:
        assert r["terms"][k]["c_shadow"][i] == 0.0 and r["terms"][k]["c_timely"][i] == 0.0
    # discount mode charges timeliness on sweep gains (sec. 11 ai), so take a
    # plan that sweeps and does not return
    j = next(i for i, p in enumerate(r["plans"]) if RETURN not in p and SWEEP in p)
    assert r["terms"]["full"]["c_shadow"][j] > 0 and r["terms"]["full"]["c_timely"][j] > 0


def test_v_togo_charges_the_trip_at_the_decision_rate(two_evals):
    """V_togo can only fall when the trip is charged; recompute one plan's."""
    cfg, r = two_evals["derived"]
    _, pl = _planner(cfg)
    rt = r["rates"]["full"]
    per_s = rt["shadow"]                       # discounted timeliness (sec. 11 ai)
    assert per_s > 0
    tau = cfg.mission.timeliness_half_life
    values = pl._cell_values(np.diag([400.0, 400.0]))["full"]
    ctx, ff = pl.ctx, rt["ff"]
    V = cfg.airframe.v_cruise
    reserve = cfg.mission.fuel_reserve * ctx.budget
    T = r["terms"]["full"]
    rng = np.random.default_rng(1)
    for i in rng.choice([i for i, p in enumerate(r["plans"]) if RETURN not in p], 5,
                        replace=False):
        seq = r["paths"][i]
        st = seq[-1].state
        t_end = st.t - seq[0].parent.state.t
        swept = {s.sweep[0] for s in seq if s.sweep is not None}
        best = 0.0
        for rr in range(ctx.n):
            for c in range(ctx.n):
                if (c, rr) in swept:
                    continue
                cx, cy = (c + 0.5) * ctx.cell, (rr + 0.5) * ctx.cell
                t = math.hypot(cx - st.x, cy - st.y) / V               # calm air
                back = math.hypot(cx - ctx.base[0], cy - ctx.base[1]) / V
                if st.fuel + ff * (t + back) + reserve <= ctx.budget:
                    tc = t + cfg.scenario.cell_sweep_time
                    best = max(best, values[rr, c] * 2 ** (-(t_end + tc) / tau) - per_s * tc)
        assert T["v_togo"][i] == pytest.approx(best, abs=1e-9)


# ------------------------------------------------------------------- aa
def test_habit_prior_marks_the_tail_and_is_zero_otherwise():
    plans = [(0, 1, 2), (1, 2, 3), (1, 0, 0), (RETURN,)]
    lnE = habit_prior(plans, (1, 2), 0.4)
    assert list(lnE) == [0.0, 0.4, 0.4, 0.0]
    assert np.all(habit_prior(plans, (), 0.4) == 0)
    assert np.all(habit_prior(plans, (1, 2), 0.0) == 0)


def test_zero_bonus_reproduces_n4_selection_exactly():
    rng = np.random.default_rng(0)
    plans = [tuple(rng.integers(0, N_PRIM, 3)) for _ in range(500)]
    G = rng.normal(0, 0.3, 500)
    q0, m0 = select(plans, G, 4.0)
    q1, m1 = select(plans, G, 4.0, habit_prior(plans, plans[3][1:], 0.0))
    assert np.array_equal(q0, q1) and np.array_equal(m0, m1)


def test_keeps_the_tail_on_a_tie_and_switches_past_the_margin():
    """Margin = commit_bonus / gamma = 0.1 nats at the defaults."""
    cfg = Config().mission
    margin = cfg.commit_bonus / cfg.gamma
    assert margin == pytest.approx(0.1)
    plans = [(SWEEP, 0, 0), (ORBIT, 0, 0)]
    tail = (SWEEP, 0)
    lnE = habit_prior(plans, tail, cfg.commit_bonus)
    for dG, keeps in [(0.0, True), (0.5 * margin, True), (1.5 * margin, False)]:
        G = np.array([dG, 0.0])                   # ORBIT better by dG
        q, marg = select(plans, G, cfg.gamma, lnE)
        assert (np.argmax(marg) == SWEEP) == keeps, dG
        q0, _ = select(plans, G, cfg.gamma)
        if dG > 0:
            assert np.argmax(q0) == 1             # without the habit, ORBIT wins
    # the odds move by exactly exp(commit_bonus)
    q, _ = select(plans, np.array([0.0, 0.0]), cfg.gamma, lnE)
    assert q[0] / q[1] == pytest.approx(math.exp(cfg.commit_bonus))


def test_agent_carries_the_chosen_plan_tail(monkeypatch):
    """The agent applies ln E from its previous decision and logs it."""
    sc = fixture("calibrate_edge")
    ag = MissionAgent(sc.known(), Config(), decide="mode")
    plans = [(SWEEP, ORBIT, 0), (ORBIT, SWEEP, 0), (ORBIT, 0, 0), (0, 0, 0)]
    calls = {"n": 0}

    def fake_eval(m, P, x, y, psi, phi, fuel, t):
        calls["n"] += 1
        z = np.zeros(len(plans))
        terms = {k: {t: z.copy() for t in TERMS} for k in MODES}
        if calls["n"] == 1:                        # SWEEP-first plan best by 1 nat
            for k in MODES:
                terms[k]["ig_search"][0] = 1.0
        rates = {k: {"shadow": 0.0, "timely": 0.0, "stake": 0.0, "n_affordable": 0,
                     "ff": 1.0} for k in MODES}
        return {"plans": plans, "terms": terms, "nodes": 0, "time_tree": 0.0,
                "time_terms": 0.0, "paths": [], "rates": rates}

    monkeypatch.setattr(ag.planner, "evaluate", fake_eval)
    ag.psi_meas = 0.0
    d1 = ag.plan()
    assert d1["action"] == SWEEP and d1["plan"] == (SWEEP, ORBIT, 0)
    assert ag.tail == (ORBIT, 0) and np.all(d1["lnE"] == 0)
    d2 = ag.plan()                                 # all tied: the tail wins
    b = Config().mission.commit_bonus
    assert list(d2["lnE"]) == [0.0, b, b, 0.0]
    assert d2["action"] == ORBIT
    assert chosen_plan(plans, d2["q"], ORBIT) in [(ORBIT, SWEEP, 0), (ORBIT, 0, 0)]


# ------------------------------------------------------------------- ad
def test_detect_mass_matches_simulation():
    """P(target in the cell and at least one look detects it), against a
    direct simulation of target placement and looks."""
    cfg = Config()
    F = ST.template(1, 2)[(0, 0)]
    K = F.shape[1]
    rng = np.random.default_rng(5)
    q = np.concatenate([[0.6], rng.dirichlet(np.ones(K * K)) * 0.4])
    exact = ST.detect_mass(q, F, cfg.sensors.camera_pd)
    n = 200_000
    s = rng.choice(len(q), n, p=q)
    hit = np.zeros(n, bool)
    f = F.reshape(F.shape[0], -1)
    inside = s > 0
    pdet = cfg.sensors.camera_pd * f[:, s[inside] - 1]          # (T, n_in)
    hit[inside] = (rng.random(pdet.shape) < pdet).any(axis=0)
    assert exact == pytest.approx(hit.mean(), abs=3e-3)
    assert ST.detect_mass(np.r_[1.0, np.zeros(K * K)], F, 0.85) == 0.0


def test_baselines_see_value_on_generated_maps():
    """Before ad, goal-only and CE valued only confirmations: their
    100th-best cell was worth 0 on generated maps."""
    cfg = Config()
    sc = generate(0, cfg)
    known = sc.known()
    ctx = MapCtx(known, cfg)
    pl = Planner(ctx, ST.SearchTerms(SearchMap(known["intel_prior"], known["cell"], cfg), cfg),
                 cfg)
    v = pl._cell_values(np.diag([25.0, 25.0]))
    for k in ("goal_only", "ce"):
        s = np.sort(v[k].ravel())[::-1]
        assert s[99] > 0.02, (k, s[99])          # 0 before ad
    r = _rates(pl, v, cfg, 100.0)
    assert r["goal_only"]["stake"] > 0.3 * r["full"]["stake"]


def test_zero_pref_detect_is_the_spec_baseline():
    cfg = _cfg(pref_detect=0.0)
    _, pl = _planner(cfg)
    v = pl._cell_values(np.diag([25.0, 25.0]))
    t = pl.terms
    for (c, r) in [(0, 0), (5, 7), (12, 3)]:
        ig, cr, _ = t.cell_value(c, r, 0)
        assert v["goal_only"][r, c] == pytest.approx(cfg.mission.pref_confirm * cr)
        assert v["full"][r, c] == pytest.approx(ig + cfg.mission.pref_confirm * cr)


# ------------------------------------------------------------- ae, af
def test_threat_drift_stages_the_scene_by_construction():
    """The fixture geometry, by dead reckoning with the true b (no agent
    flown): the believed straight route clears the threat, the true track
    enters it, and the mirror's true track stays clear."""
    from world.scenario import fixture as fx
    for name, enters in (("threat_drift", True), ("threat_drift_mirror", False)):
        sc = fx(name)
        assert sc.zones.jammed[0].contains(*sc.base)          # GPS-denied launch
        (tz,) = sc.zones.threats
        b = sc.heading_bias
        ys = np.arange(sc.base[1], 45000.0, 50.0)
        R = np.array([[math.cos(-b), -math.sin(-b)], [math.sin(-b), math.cos(-b)]])
        tr = (R @ np.vstack([np.zeros_like(ys), ys - sc.base[1]])).T + sc.base
        believed = np.hypot(sc.base[0] - tz.center[0], ys - tz.center[1]).min() - tz.radius
        truth = np.hypot(tr[:, 0] - tz.center[0], tr[:, 1] - tz.center[1]).min() - tz.radius
        assert believed == pytest.approx(700.0, abs=1.0)
        assert (truth < -500.0) if enters else (truth > 2000.0)


def test_graded_headwind_prior_lets_the_shadow_price_move():
    from world.scenario import fixture as fx
    cfg = Config()
    sc = fx("headwind_fuel_graded", cfg)
    assert len(np.unique(np.round(sc.intel_prior, 6))) > 100
    known = sc.known()
    ctx = MapCtx(known, cfg)
    pl = Planner(ctx, ST.SearchTerms(SearchMap(known["intel_prior"], known["cell"], cfg), cfg),
                 cfg)
    v = pl._cell_values(np.diag([25.0, 25.0]))
    lo = _rates(pl, v, cfg, 0.0)["full"]["shadow"]
    hi = _rates(pl, v, cfg, 0.75 * pl.ctx.budget)["full"]["shadow"]
    assert hi > 1.5 * lo


# ------------------------------------------------------------- compute (N5)
def test_mc_terms_in_c_match_numpy():
    """Same draws, same estimator: the C loop must reproduce the numpy one
    to rounding, on full sweeps at several beliefs."""
    cfg = Config()
    if ST._mclib() is None:
        pytest.skip("no C compiler")
    rng = np.random.default_rng(3)
    for d, b in [(1, 0), (-1, 2), (1, 5), (-1, -1)]:
        F = np.concatenate([ST.template(d, b)[(0, 0)], ST.template(-d, b)[(0, 0)]])
        K2 = F.shape[1] * F.shape[2]
        for qa in (0.99, 0.6, 0.1):
            q = np.concatenate([[qa], rng.dirichlet(np.ones(K2)) * (1 - qa)])
            c = ST.mc_terms(q, F, cfg)
            p = ST.mc_terms(q, F, cfg, use_c=False)
            assert c[0] == pytest.approx(p[0], rel=1e-9, abs=1e-12)
            assert c[1] == pytest.approx(p[1], rel=1e-9, abs=1e-12)


def test_rollout_in_c_matches_numpy():
    """Random beliefs, headings and measurement schedules with padding: the
    C rollout reproduces the numpy one to rounding."""
    from mission import rollout as RO
    from estimation.nav_ekf import NavParams
    if RO._rlib() is None:
        pytest.skip("no C compiler")
    cfg = Config()
    p = NavParams.from_config(cfg)
    rng = np.random.default_rng(11)
    B, T = 40, 30
    m0 = np.zeros((B, 8))
    m0[:, :2] = rng.uniform(0, 60000, (B, 2))
    m0[:, 2:4] = rng.normal(0, 8, (B, 2))
    m0[:, 4] = rng.normal(0, 0.03, B)
    m0[:, 5] = rng.normal(0, 0.02, B)
    m0[:, 6:8] = rng.normal(0, 1, (B, 2))
    A = rng.normal(size=(B, 8, 8)) * np.array([30, 30, 3, 3, 0.02, 0.01, 1, 1])
    P0 = A @ np.swapaxes(A, 1, 2) + 1e-3 * np.eye(8)
    bl = np.zeros((B, T, 8))
    lens = rng.integers(1, T + 1, B)
    for i in range(B):
        L = lens[i]
        bl[i, :L, 0] = rng.uniform(0.5, 5, L)
        bl[i, :L, 1] = rng.uniform(-np.pi, np.pi, L)
        for c in range(2, 6):
            bl[i, :L, c] = rng.integers(0, 4, L) * (rng.random(L) < 0.6)
        bl[i, :L, 6:8] = m0[i, :2] + rng.normal(0, 100, (L, 2))
    V = np.full(B, cfg.airframe.v_cruise)
    R0 = RO.resolution(cfg)
    a = RO.rollout(m0, P0, bl, V, p, R0=R0)
    b = RO.rollout(m0, P0, bl, V, p, R0=R0, use_c=False)
    for key in ("P_end", "m_end", "P_xy", "ig_nav", "ig_nav_step"):
        assert np.allclose(a[key], b[key], rtol=1e-7, atol=1e-6), key   # summation order


# ------------------------------------------------------------- ag (pending)
def test_return_is_charged_the_stake_it_forfeits(two_evals):
    _, r = two_evals["derived"]
    for k in MODES:
        S = r["rates"][k]["stake"]
        for i, p in enumerate(r["plans"]):
            want = S if p[-1] == RETURN else 0.0
            assert r["terms"][k]["c_forfeit"][i] == pytest.approx(want)
    assert r["rates"]["full"]["stake"] > 1.0
    _, rc = two_evals["constant"]                       # N4 settings: no forfeit
    assert all(np.all(rc["terms"][k]["c_forfeit"] == 0) for k in MODES)


def test_no_early_return_on_a_generated_map():
    """Before ag, every planning agent turned home within minutes on 13 of
    14 generated maps (timeliness charged every plan but Return)."""
    from mission.guidance import RETURN as R_
    cfg = Config()
    out = fly_mission_short(generate(0, cfg), cfg, minutes=45)
    assert R_ not in [d["action"] for d in out["decisions"]]


def fly_mission_short(sc, cfg, minutes):
    from sim.mission import fly_mission
    return fly_mission(sc, mode="goal_only", seed=0, cfg=cfg, decide="sample",
                       max_time=minutes * 60)


def test_denied_launch_geometry():
    """H5.6 fixtures: base inside the zone, its GPS edge d km south, the hot
    cells north of the zone, no threat, no landmark within 15 km of the route."""
    from world.scenario import fixture as fx, DENIED_LAUNCH
    for name in DENIED_LAUNCH:
        sc = fx(name)
        z = sc.zones.jammed[0]
        d = float(name.split("_")[-1]) * 1000.0
        assert z.contains(*sc.base)
        assert sc.base[1] - z.vertices[:, 1].min() == pytest.approx(d)
        assert not z.contains(sc.base[0], sc.base[1] - d - 100.0)
        assert not sc.zones.threats
        assert all(abs(l.position[0] - sc.base[0]) > 15000 for l in sc.zones.landmarks)
        for c, r in sc.targets:
            assert not z.contains(*sc.cell_center(c, r))


@pytest.mark.slow
def test_no_wandering_or_resweeping_on_generated_maps():
    """Sec. 11 ai: under the per-minute timeliness charge, seed 3 made 1 sweep
    in 2 h (wandering) and seed 1 swept 10 cells 18 times. Discounted, both
    sweep steadily and on fresh cells."""
    from sim.mission import fly_mission
    from mission.guidance import SWEEP as SW_
    cfg = Config()
    for seed in (1, 3):
        sc = generate(seed, cfg)
        ctx = MapCtx(sc.known(), cfg)
        out = fly_mission(sc, mode="full", seed=seed, cfg=cfg, decide="sample", max_time=7200)
        sw = [ctx.cell_of(d["x"], d["y"]) for d in out["decisions"] if d["action"] == SW_]
        assert len(sw) >= 15, (seed, len(sw))
        assert len(set(sw)) >= 0.9 * len(sw), (seed, len(sw), len(set(sw)))


# ------------------------------------------------------------------- aj
def _one_cell_map(p_cell=0.4):
    from estimation.search_map import SearchMap
    cfg = Config()
    prior = np.full((3, 3), 0.01)
    prior[1, 1] = p_cell
    return cfg, SearchMap(prior, 3000.0, cfg)


def test_undetected_mass_matches_enumeration():
    """One look over the centre cell: U_j against a brute-force sum over
    (state, in footprint, detected, false alarm)."""
    cfg, sm = _one_cell_map()
    K = sm.K
    m, P = np.array([4500.0, 4500.0]), np.diag([400.0, 400.0])
    r0, c0, f = sm.coverage(m, P)
    for detect in (True, False):
        cfg2, s2 = _one_cell_map()
        U0 = s2.U.copy()
        s2.update(detect, m, P)
        pd, pfa = s2.pd, s2.pfa
        sl = (slice(K, 2 * K), slice(K, 2 * K))
        fb = f[(1 - r0) * K:(2 - r0) * K, (1 - c0) * K:(2 - c0) * K]
        u0, q0 = U0[sl], U0[sl]
        # joint over (target in j or absent) x (look outcome)
        if detect:
            undet = u0 * (1 - fb) * pfa                 # outside footprint, false alarm
            Z = (1 - q0.sum()) * pfa + (q0 * (fb * pd + (1 - fb) * pfa)).sum()
        else:
            undet = u0 * (fb * (1 - pd) + (1 - fb) * (1 - pfa))
            Z = (1 - q0.sum()) * (1 - pfa) + (q0 * (1 - fb * pd - (1 - fb) * pfa)).sum()
        assert np.allclose(s2.U[sl], undet / Z, rtol=1e-10, atol=1e-15), detect


def test_undetected_mass_equals_presence_until_a_detection():
    cfg, sm = _one_cell_map()
    rng = np.random.default_rng(2)
    for _ in range(20):
        sm.update(False, rng.uniform(2500, 6500, 2), np.diag([900.0, 900.0]))
    assert np.allclose(sm.U, sm.Q, rtol=1e-12, atol=1e-18)
    sm.update(True, np.array([4500.0, 4500.0]), np.diag([100.0, 100.0]))
    assert np.all(sm.U <= sm.Q + 1e-15) and sm.U.sum() < sm.Q.sum()


def test_resweep_reward_collapses_after_a_detection():
    """Sec. 11 aj: a sweep that detects leaves little undetected mass in the
    swath, so sweeping the cell again is worth far less U_detect; presence
    alone (ad as first built) rose instead."""
    from mission.guidance import MapCtx
    cfg, sm = _one_cell_map(0.4)
    terms = ST.SearchTerms(sm, cfg)
    off = ST.SearchTerms(sm, _cfg(detect_new_only=False))
    before = terms.cell_value(1, 1, 0)[2]
    F = ST.template(1, 0)[(0, 0)]                      # one sweep's looks, over cell (1, 1)
    xs = np.linspace(3000, 6000, F.shape[0])
    for t in range(F.shape[0]):                        # detections along the swath
        sm.update(True, np.array([xs[t], 4500.0]), np.diag([25.0, 25.0]))
    after_new = terms.cell_value(1, 1, 0)[2]
    after_old = off.cell_value(1, 1, 0)[2]
    assert after_old > before                          # ad: re-finding pays more
    assert after_new < 0.25 * after_old                # aj: it does not


def test_threat_covered_cells_are_charged_their_exposure():
    """Sec. 11 am: a cell's one-sweep value (V_togo, shadow price, stake) pays
    the threat exposure of sweeping it. On pilot map 1000 the eight best
    cells under the old rule sat inside a threat zone."""
    import numpy as np
    from mission.agent import MissionAgent
    from world.scenario import generate_crossing
    vals = {}
    for flag in (False, True):
        cfg = Config()
        cfg.mission.cell_value_threat = flag
        sc = generate_crossing(1000, cfg, across=20000.0, wind_speed=20.0, flow_dropout=0.2)
        ag = MissionAgent(sc.known(), cfg, mode="full", seed=1000)
        share = ag.planner._threat_share()
        vals[flag] = ag.planner._cell_values(np.diag([25.0, 25.0]))
    covered = share >= 0.99
    assert covered.sum() >= 10
    for k in ("full", "goal_only", "ce"):
        assert np.all(vals[False][k][covered] > 0)          # old rule: worth sweeping
        assert np.all(vals[True][k][covered] < 0)           # am: not worth the exposure
        free = share == 0
        assert np.allclose(vals[True][k][free], vals[False][k][free])
