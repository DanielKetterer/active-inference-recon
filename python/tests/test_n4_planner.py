"""N4 acceptance: the mission planner (model sec. 6, rulings 11 r to w).

The fixture scenes (H4.1 to H4.6 in documentation/hypotheses.md) are in
test_n4_scenes.py, marked `scene` (about an hour)."""

import ast
import dataclasses
import math
import os

import numpy as np
import pytest

from config import Config, hazard_price
from estimation import nav_ekf as E
from estimation.search_map import SearchMap
from mission import rollout as RO
from mission import search_terms as ST
from mission.agent import MissionAgent
from mission.guidance import MapCtx, ORBIT, LANDMARK, SWEEP, RETURN, TRANSIT, Primitive, plan_path, PlanState
from mission.planner import Planner, G_of, select, epistemic_pragmatic, MODES, TERMS
from world.scenario import fixture

HERE = os.path.dirname(os.path.abspath(__file__))
MISSION_DIR = os.path.join(HERE, "..", "mission")


def _planner(name="calibrate_edge", cfg=None, jammed=True):
    cfg = cfg or Config()
    sc = fixture(name, cfg)
    known = sc.known()
    if not jammed:
        known["jammed"] = []
    ctx = MapCtx(known, cfg)
    sm = SearchMap(known["intel_prior"], known["cell"], cfg)
    return sc, ctx, sm, Planner(ctx, ST.SearchTerms(sm, cfg), cfg), cfg


def _gps_belief(cfg, pos, minutes=5.0, flow=True):
    """A belief after straight northbound flight with GPS (and flow)."""
    p = E.NavParams.from_config(cfg)
    m, P = E.initial(np.asarray(pos, float), p)
    V, psi = cfg.airframe.v_cruise, math.pi / 2
    for t in range(int(minutes * 60)):
        m, P = E.predict(m, P, V, psi, 1.0, 10, p)
        kinds = ["gps_pos", "gps_vel"] + (["flow"] if flow and t % 2 == 0 else [])
        for k in kinds:
            m, P, _ = E.update(m, P, E.MODELS[k][0](m, V, psi), k, V, psi, p)
    m[:2] = pos
    return m, P


@pytest.fixture(scope="module")
def evaluated():
    sc, ctx, sm, pl, cfg = _planner()
    m, P = _gps_belief(cfg, sc.base + np.array([0.0, 6000.0]))
    r = pl.evaluate(m, P, m[0], m[1], math.pi / 2, 0.0, 50.0)
    return sc, pl, cfg, m, P, r


# ------------------------------------------------------------- decomposition
def test_G_equals_sum_of_terms_and_decomposition_identities(evaluated):
    sc, pl, cfg, m, P, r = evaluated
    for mode in MODES:
        T = r["terms"][mode]
        G = G_of(r["terms"], mode)
        direct = (-T["ig_nav"] - T["ig_search"] - T["u_confirm"] - T["u_detect"] - T["v_togo"]
                  + T["c_threat"] + T["c_fuel"] + T["c_shadow"] + T["c_timely"] + T["c_forfeit"]
                  + T["c_time"])
        assert np.allclose(G, direct, atol=1e-10)
        epi, prag = epistemic_pragmatic(r["terms"], mode)
        assert np.allclose(G, -(epi + prag), atol=1e-10)
        q, marg = select(r["plans"], G, cfg.mission.gamma)
        assert q.sum() == pytest.approx(1.0, abs=1e-12)
        assert marg.sum() == pytest.approx(1.0, abs=1e-12)
        for a in range(len(marg)):
            assert marg[a] == pytest.approx(sum(qi for pi, qi in zip(r["plans"], q)
                                                if pi[0] == a), abs=1e-12)
    # the baselines drop exactly the terms they should
    assert np.all(r["terms"]["goal_only"]["ig_nav"] == 0)
    assert np.all(r["terms"]["goal_only"]["ig_search"] == 0)
    assert np.all(r["terms"]["ce"]["ig_nav"] == 0)
    assert np.all(r["terms"]["ce"]["ig_search"] == 0)
    # same exposure under the same covariance, each at its own stake's price (ruling be)
    price = {k: hazard_price(evaluated[2], "threat_per_min", r["rates"][k]["stake"])
             for k in ("goal_only", "full")}
    assert r["terms"]["full"]["c_threat"].max() > 0
    assert np.allclose(r["terms"]["goal_only"]["c_threat"] / price["goal_only"],
                       r["terms"]["full"]["c_threat"] / price["full"])


def test_plan_terms_match_independent_recomputation(evaluated):
    """Each plan's terms, recomputed from its nodes by other code paths."""
    sc, pl, cfg, m, P, r = evaluated
    T = r["terms"]["full"]
    R0 = RO.resolution(cfg)
    ld = lambda P: np.linalg.slogdet(P[2:6, 2:6] + R0)[1]
    rng = np.random.default_rng(0)
    idx = rng.choice(len(r["plans"]), 40, replace=False)
    for i in idx:
        seq = r["paths"][i]
        # IG_nav telescopes: net from the root's belief to the leaf's
        assert T["ig_nav"][i] == pytest.approx(0.5 * (ld(P) - ld(seq[-1].P)), abs=1e-9)
        # time cost (sec. 11 z): Return is not charged; derived rates, no constant
        on = [s for s in seq if s.prim != RETURN]
        dur = sum(len(s.path.xs) - 1 for s in on) * cfg.mission.path_dt
        burn = sum(s.path.fuel_used for s in on)
        rt = r["rates"]["full"]
        assert T["c_time"][i] == 0.0
        # timeliness discounts the plan's search gains to the mean end time of
        # its sweeps (sec. 11 ai)
        t0 = seq[0].parent.state.t
        ends = [s.state.t - t0 for s in seq if s.sweep is not None]
        lost = 1 - 2 ** (-np.mean(ends) / cfg.mission.timeliness_half_life) if ends else 0.0
        gain = T["u_confirm"][i] + T["u_detect"][i] + T["ig_search"][i]
        assert T["c_timely"][i] == pytest.approx(lost * gain, rel=1e-9, abs=1e-12)
        assert T["c_shadow"][i] == pytest.approx(rt["shadow"] / rt["ff"] * burn, rel=1e-6,
                                                 abs=1e-12)
        # search terms: direct sum over cells of the cell terms
        sweeps = [s.sweep for s in seq if s.sweep is not None]
        if sweeps:
            per = {}
            for (c, rr), d, b in sweeps:
                for (dc, dr), F in ST.template(d, b, pl.terms.key).items():
                    if 0 <= c + dc < 20 and 0 <= rr + dr < 20:
                        per.setdefault((c + dc, rr + dr), []).append(F)
            ig = sum(ST.cell_terms(pl.terms.cell_q(*k), np.concatenate(v), cfg)[0]
                     for k, v in per.items())
            assert T["ig_search"][i] == pytest.approx(ig, abs=1e-9)
            fd = sum(ST.detect_mass(pl.terms.cell_u(*k), np.concatenate(v),
                                    cfg.sensors.camera_pd) for k, v in per.items())
            assert T["u_detect"][i] == pytest.approx(cfg.mission.pref_detect * fd, abs=1e-9)


def test_threat_probability_matches_monte_carlo():
    sc, ctx, sm, pl, cfg = _planner("landmark_detour")
    c, rad = ctx.threats[0]
    rng = np.random.default_rng(3)
    for off, sig in [((rad - 300.0, 0.0), 400.0), ((rad + 800.0, 0.0), 900.0),
                     ((0.0, rad), 1500.0)]:
        mu = c + np.array(off)
        Pxy = np.array([[sig ** 2, 0.3 * sig ** 2], [0.3 * sig ** 2, 0.7 * sig ** 2]])
        gh, _ = pl._p_threat(mu[None], Pxy[None])
        x = rng.multivariate_normal(mu, Pxy, 400_000)
        mc = np.mean(((x - c) ** 2).sum(1) <= rad ** 2)
        assert gh[0] == pytest.approx(mc, abs=0.02)


# --------------------------------------------- Gaussian IG: tier 1 (exact)
def test_rollout_matches_nav_ekf_exactly():
    """The batched rollout equals nav_ekf.predict/update with the same
    linearization points and measurement counts (sec. 11 u, tier 1)."""
    cfg = Config()
    p = E.NavParams.from_config(cfg)
    rng = np.random.default_rng(1)
    R0 = RO.resolution(cfg)
    for case in range(3):
        m, P = E.initial(np.array([1000.0, 2000.0]), p)
        m[2:6] = rng.normal(0, [3.0, 3.0, 0.02, 0.01])
        m[6:] = rng.normal(0, 0.5, 2)
        V = 104.0
        blocks = np.array([(5.0, rng.uniform(-3, 3), rng.integers(0, 6), rng.integers(0, 6),
                            rng.integers(0, 3), rng.integers(0, 2), 0, 0) for _ in range(15)],
                          float)
        mr, Pr = m.copy(), P.copy()
        step = 0.0
        for b in blocks:
            mr, Pr = E.predict(mr, Pr, V, b[1], b[0], int(b[0] * 10), p)
            ld0 = np.linalg.slogdet(Pr[2:6, 2:6])[1]
            for kind, col in RO.KINDS:
                for _ in range(int(b[col])):
                    mr, Pr, _ = E.update(mr, Pr, E.MODELS[kind][0](mr, V, b[1]), kind, V, b[1], p)
            step += 0.5 * (ld0 - np.linalg.slogdet(Pr[2:6, 2:6])[1])
        out = RO.rollout(m[None], P[None], blocks[None], np.array([V]), p, R0=R0)
        assert np.max(np.abs(out["P_end"][0] - Pr)) <= 1e-8 * np.max(np.abs(Pr))
        net = 0.5 * (np.linalg.slogdet(P[2:6, 2:6] + R0)[1]
                     - np.linalg.slogdet(Pr[2:6, 2:6] + R0)[1])
        assert out["ig_nav"][0] == pytest.approx(net, abs=1e-8)
        assert out["ig_nav_step"][0] == pytest.approx(step, abs=1e-8)


def test_resolution_ig_is_the_coarse_grained_mutual_information():
    """(1/2) ln det(P0 + R0)/det(P1 + R0) equals I(o; s + eps) computed from
    the joint Gaussian of (z, o) for a linear observation."""
    rng = np.random.default_rng(2)
    A = rng.normal(size=(4, 4))
    P0 = A @ A.T + np.eye(4)
    R0 = np.diag(rng.uniform(0.1, 2.0, 4))
    H = rng.normal(size=(3, 4))
    Rn = np.diag(rng.uniform(0.5, 2.0, 3))
    S = H @ P0 @ H.T + Rn
    P1 = P0 - P0 @ H.T @ np.linalg.solve(S, H @ P0)
    # joint of z = s + eps and o = H s + n
    Szz, Szo, Soo = P0 + R0, P0 @ H.T, S
    J = np.block([[Szz, Szo], [Szo.T, Soo]])
    mi = 0.5 * (np.linalg.slogdet(Szz)[1] + np.linalg.slogdet(Soo)[1] - np.linalg.slogdet(J)[1])
    assert mi == pytest.approx(0.5 * (np.linalg.slogdet(P0 + R0)[1]
                                      - np.linalg.slogdet(P1 + R0)[1]), abs=1e-10)


# ------------------------------------------- GPS everywhere (sec. 11 r)
def _known_calibration_cfg():
    cfg = Config()
    nav = dataclasses.replace(cfg.nav, wind_std=0.0, bias_rw=0.0, scale_rw=0.0)
    return dataclasses.replace(cfg, nav=nav)


def _known_eval(eps, use_R0):
    cfg = _known_calibration_cfg()
    sc, ctx, sm, pl, cfg = _planner(cfg=cfg, jammed=False)
    if not use_R0:
        pl.R0 = np.zeros((4, 4))
    p = E.NavParams.from_config(cfg)
    m, P = E.initial(sc.base, p)
    m[2:6] = [5.0, -3.0, 0.01, 0.02]
    P[2:6, :] = P[:, 2:6] = 0.0
    P[2:6, 2:6] = eps * np.diag([1.0, 1.0, 1e-4, 1e-4])
    return pl.evaluate(m, P, m[0], m[1], math.pi / 2, 0.0, 0.0)["terms"]["full"]["ig_nav"]


def test_ig_nav_is_zero_with_wind_bias_and_scale_known():
    """As built (with R0): known calibration gives IG_nav = 0 to 1e-8."""
    assert np.max(np.abs(_known_eval(1e-14, True))) < 1e-8


def test_plain_ig_nav_vanishes_linearly_as_calibration_becomes_known():
    """Without R0 the log-det is undefined at zero variance, so the test is
    the limit: IG_nav falls in proportion to the prior variance. Information
    leaking in from position would not scale this way."""
    a, b = _known_eval(1e-8, False), _known_eval(1e-10, False)
    assert np.max(np.abs(b)) < 1e-4
    big = a > 1e-6
    assert big.any()
    assert np.allclose(a[big] / b[big], 100.0, rtol=0.1)


def test_ig_nav_is_positive_when_bias_and_scale_are_unknown():
    """The companion that fails if IG_nav is zero for the wrong reason."""
    cfg = _known_calibration_cfg()
    sc, ctx, sm, pl, cfg = _planner(cfg=cfg, jammed=False)
    p = E.NavParams.from_config(cfg)
    m, P = E.initial(sc.base, p)
    r = pl.evaluate(m, P, m[0], m[1], math.pi / 2, 0.0, 0.0)
    orbit_first = [i for i, pi in enumerate(r["plans"]) if pi[0] == ORBIT]
    assert min(r["terms"]["full"]["ig_nav"][i] for i in orbit_first) > 0.5


# ------------------------------------------------------- search terms (11 s)
def _cell_q(p):
    return np.concatenate([[1 - p], np.full(36, p / 36)])


@pytest.mark.parametrize("p", [0.02, 0.3, 0.9])
def test_mc_terms_match_exact_enumeration(p):
    cfg = Config()
    F = ST.template(1, 3)[(0, 0)]
    order = np.argsort(-F.reshape(len(F), -1).max(1))
    for n in (6, 10, 12):
        Fs = F[order[:n]]
        ig_e, cr_e = ST.exact_terms(_cell_q(p), Fs, cfg)
        ig_m, cr_m = ST.mc_terms(_cell_q(p), Fs, cfg)
        assert ig_m == pytest.approx(ig_e, rel=0.05, abs=2e-3)
        assert cr_m == pytest.approx(cr_e, abs=0.01)


def test_full_sweep_mc_matches_a_large_reference():
    cfg = Config()
    for b, key in ((0, (0, 0)), (6, (0, 0)), (3, (0, 1))):
        F = ST.template(1, b)[key]
        q = _cell_q(0.5)
        ref = np.mean([ST.mc_terms(q, F, cfg, U=np.random.default_rng(s).random((8192, 64)))[0]
                       for s in range(3)])
        assert ST.mc_terms(q, F, cfg)[0] == pytest.approx(ref, rel=0.05)


def test_joint_information_never_exceeds_sum_of_single_looks():
    cfg = Config()
    F = ST.template(1, 3)[(0, 0)]
    for p in (0.05, 0.5):
        q = _cell_q(p)
        joint = ST.cell_terms(q, F, cfg)[0]
        singles = sum(ST.exact_terms(q, F[t:t + 1], cfg)[0] for t in range(len(F)))
        assert joint <= singles + 1e-9
        if p >= 0.5:
            assert joint < 0.9 * singles      # overlapping looks really do overlap


def test_single_look_matches_search_map_expected_information():
    cfg = Config()
    sm = SearchMap(np.random.default_rng(4).uniform(0.02, 0.6, (20, 20)), 3000.0, cfg)
    for pos, sig in (((31500.0, 40400.0), 0.0), ((30700.0, 41800.0), 80.0),
                     ((32900.0, 39100.0), 600.0)):
        P = sig * sig * np.eye(2)
        r0, c0, f = sm.coverage(pos, P)
        K = sm.K
        tot = 0.0
        for i in range(f.shape[0] // K):
            for j in range(f.shape[1] // K):
                blk = f[i * K:(i + 1) * K, j * K:(j + 1) * K]
                if blk.max() <= 1e-12:
                    continue
                Q = sm.Q[(r0 + i) * K:(r0 + i + 1) * K, (c0 + j) * K:(c0 + j + 1) * K]
                q = np.concatenate([[1 - Q.sum()], Q.ravel()])
                tot += ST.exact_terms(q, blk[None], cfg)[0]
        assert tot == pytest.approx(sm.expected_information(pos, P), abs=1e-9)


# ------------------------------------------------------------ pymdp check
def test_search_terms_match_pymdp():
    """Information gain: pymdp's spm_MDP_G on the same one-look model.
    Utility: pymdp applies log softmax to C, so
    U_confirm = calc_expected_utility + logsumexp(C) (sec. 11 u)."""
    pytest.importorskip("pymdp")
    from pymdp import control, maths, utils
    cfg = Config()
    F = ST.template(1, 0)[(0, 0)]
    t = int(np.argmax(F.reshape(len(F), -1).max(1)))
    s = cfg.sensors
    for p in (0.05, 0.5, 0.93):
        q = _cell_q(p)
        f = F[t].ravel()
        l1 = np.concatenate([[s.camera_pfa], f * s.camera_pd + (1 - f) * s.camera_pfa])
        A = utils.obj_array(1)
        A[0] = np.vstack([l1, 1 - l1])                      # [detect, miss] x states
        qs = utils.obj_array(1)
        qs[0] = q
        ig_ours, cross = ST.exact_terms(q, F[t:t + 1], cfg)
        # pymdp 0.0.7.1 floors log arguments at exp(-16): that floor is the
        # whole 2.3e-7 difference. Its formula without the floor agrees to 1e-12.
        assert maths.spm_MDP_G(A, qs) == pytest.approx(ig_ours, abs=1e-6)
        po, qo_ = A[0], A[0] @ q
        no_floor = (q * (po * np.log(po)).sum(0)).sum() - qo_ @ np.log(qo_)
        assert no_floor == pytest.approx(ig_ours, abs=1e-12)
        # utility: does a detection cross the threshold?
        post_det = 1 - q[0] * s.camera_pfa / (A[0][0] @ q)
        pref = cfg.mission.pref_confirm
        C = utils.obj_array(1)
        C[0] = np.array([pref if post_det >= cfg.mission.confirm_threshold and 1 - q[0] < 0.95
                         else 0.0, 0.0])
        qo = utils.obj_array(1)
        qo[0] = A[0] @ q
        lse = float(np.log(np.exp(C[0]).sum()))
        u_pymdp = control.calc_expected_utility([qo], C) + lse
        assert pref * cross == pytest.approx(u_pymdp, abs=1e-6)


# --------------------------------------------------------- primitives
def test_primitives_prune_where_they_cannot_apply():
    sc, ctx, sm, pl, cfg = _planner()
    x, y = sc.base
    assert not Primitive(6, ctx, x, y, 0.0).feasible            # Transit S off the map
    assert not Primitive(11, ctx, x, y, 0.0).feasible           # Exit outside any zone
    assert Primitive(11, ctx, 30000.0, 32000.0, 0.0).feasible
    lm = ctx.landmarks[0]
    assert not Primitive(LANDMARK, ctx, lm[0] + 300, lm[1], 0.0).feasible


def test_planned_orbit_turns_once_and_sweep_takes_about_its_budget():
    sc, ctx, sm, pl, cfg = _planner(jammed=False)
    st = PlanState(31500.0, 21000.0, math.pi / 2, 0.0, 0.0, 0.0)
    orb = plan_path(ORBIT, st, ctx, (0.0, 0.0), 103.0, 0.0, pl.g3.fuel_flow, 4760.0)
    assert orb.duration == pytest.approx(2 * math.pi * 103.0 / (9.80665 * math.tan(cfg.mission.orbit_bank)), rel=0.1)
    sw = plan_path(SWEEP, PlanState(31500.0, 22800.0, -math.pi / 2, 0.0, 0.0, 0.0), ctx,
                   (0.0, 0.0), 103.0, 0.0, pl.g3.fuel_flow, 4760.0)
    assert 200.0 < sw.duration < 320.0


# --------------------------------------------------------- truth guard
FORBIDDEN = {"heading_bias", "airspeed_scale", "wind_steady", "target_positions", "targets",
             "x_true", "fuel_budget_true"}


def test_agent_code_never_touches_truth():
    for fn in os.listdir(MISSION_DIR):
        if not fn.endswith(".py"):
            continue
        tree = ast.parse(open(os.path.join(MISSION_DIR, fn)).read())
        for node in ast.walk(tree):
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                mod = getattr(node, "module", None) or ""
                names = [a.name for a in node.names]
                for bad in ("sim", "sensors", "world.scenario", "world.wind"):
                    assert not mod.startswith(bad), f"{fn} imports {mod}"
                    assert not any(n.startswith(bad) for n in names), f"{fn} imports {names}"
            if isinstance(node, ast.Attribute):
                assert node.attr not in FORBIDDEN, f"{fn} reads .{node.attr}"


def test_agent_receives_only_known_map_and_sensor_outputs(monkeypatch):
    from sim import mission as SM
    sc = fixture("calibrate_edge")
    seen = {"init": None, "obs": set()}
    orig_init, orig_obs = MissionAgent.__init__, MissionAgent.observe

    def init(self, known, *a, **k):
        seen["init"] = set(known)
        orig_init(self, known, *a, **k)

    def obs(self, t, o):
        seen["obs"] |= set(o)
        orig_obs(self, t, o)
    monkeypatch.setattr(MissionAgent, "__init__", init)
    monkeypatch.setattr(MissionAgent, "observe", obs)
    SM.fly_mission(sc, seed=0, max_time=60.0, decide="mode")
    assert seen["init"] == set(sc.known())
    assert seen["obs"] <= {"air", "heading", "gps", "flow", "landmark", "camera", "fuel"}


def test_c_path_integrator_matches_python_reference():
    from aircraft.guidance3dof import Guidance3DOF
    from mission.guidance import plan_path_fast, N_PRIM, _lib
    if _lib() is None:
        pytest.skip("no C compiler: the planner falls back to the Python path")
    cfg = Config()
    sc = fixture("calibrate_edge_noflow", cfg)
    ctx = MapCtx(sc.known(), cfg)
    g3 = Guidance3DOF(cfg)
    rng = np.random.default_rng(0)
    for _ in range(25):
        st = PlanState(rng.uniform(5000, 55000), rng.uniform(5000, 55000), rng.uniform(-3, 3),
                       rng.uniform(-0.4, 0.4), rng.uniform(0, 500), 0.0)
        w, V, b = tuple(rng.uniform(-20, 20, 2)), rng.uniform(95, 110), rng.uniform(-0.05, 0.05)
        for k in range(N_PRIM):
            a = plan_path(k, st, ctx, w, V, b, g3.fuel_flow, 4760.0)
            c = plan_path_fast(k, st, ctx, w, V, b, g3, 4760.0)
            assert a.feasible == c.feasible
            if a.feasible:
                assert a.blocks.shape == c.blocks.shape
                assert np.max(np.abs(a.blocks - c.blocks)) < 1e-9
                assert c.duration == pytest.approx(a.duration, abs=1e-9)
                assert c.end.fuel == pytest.approx(a.end.fuel, abs=1e-9)


@pytest.mark.parametrize("d,ang", [(600, 90), (1000, 60), (1500, 120), (2500, 90)])
def test_goto_escapes_an_orbit_lock_in_still_air(d, ang):
    """Ruling al: before it, these starts orbited the base until the primitive
    timed out (pure pursuit at goto_bank, target inside the turning circle,
    no wind to drift the orbit). They must now arrive, in C and in Python alike."""
    from aircraft.guidance3dof import Guidance3DOF
    from mission.guidance import plan_path_fast, _lib, goto_radius
    cfg = Config()
    sc = fixture("calibrate_edge_noflow", cfg)
    ctx = MapCtx(sc.known(), cfg)
    g3 = Guidance3DOF(cfg)
    bx, by = ctx.base
    a = math.radians(ang)
    st = PlanState(bx - d * math.cos(a), by - d * math.sin(a), 0.0, 0.0, 0.0, 0.0)
    p = plan_path(RETURN, st, ctx, (0.0, 0.0), 103.0, 0.0, g3.fuel_flow, 4760.0)
    # arrives well inside the timeout: one lock orbit, the run-out, the turn back
    assert p.duration < 0.25 * cfg.mission.primitive_timeout
    assert math.hypot(p.end.x - bx, p.end.y - by) < cfg.mission.arrive_radius
    assert 1500.0 < goto_radius(cfg) < 2500.0
    if _lib() is not None:
        c = plan_path_fast(RETURN, st, ctx, (0.0, 0.0), 103.0, 0.0, g3, 4760.0)
        assert c.duration == pytest.approx(p.duration, abs=1e-9)
        assert np.max(np.abs(p.blocks - c.blocks)) < 1e-9


def _fly_goto_noisy(ctx, x, y, psi, seed, sd_psi=math.radians(1.0), sd_pos=20.0):
    """Kinematic aircraft (cruise speed, first-order bank lag) flown by
    Primitive.command with a noisy believed heading and position, as in
    flight. Returns the time to arrival, capped at 1800 s."""
    from mission.guidance import Primitive
    rng = np.random.default_rng(seed)
    V, dt, tau, phi, t = 103.0, 0.1, 1.0, 0.0, 0.0
    pr = Primitive(RETURN, ctx, x, y, psi)
    while t < 1800.0:
        phi_c, _, done = pr.command(x + rng.normal(0, sd_pos), y + rng.normal(0, sd_pos),
                                    psi + rng.normal(0, sd_psi))
        if done:
            return t
        phi += (phi_c - phi) * dt / tau
        psi += 9.80665 * math.tan(phi) / V * dt
        x += V * math.cos(psi) * dt
        y += V * math.sin(psi) * dt
        t += dt
    return t


def test_goto_does_not_flip_between_run_out_and_pursuit():
    """Ruling al, revised after pilot 1001: the first version rechecked the
    turning circles while pursuing. With estimate noise near the boundary the
    check flipped, and the aircraft alternated between flying level and
    turning (one flown sweep approach took about 280 s too long). The
    noiseless planner model never shows it, so this flies the guidance law
    with noisy estimates. The five starts below took 330 to 408 s under the
    first version (39 of 576 grid starts over 300 s); decided once, none do."""
    import copy
    cfg = Config()
    sc = fixture("calibrate_edge_noflow", cfg)
    known = copy.deepcopy(sc.known())
    known["base"] = np.array([30000.0, 30000.0])
    ctx = MapCtx(known, cfg)
    starts = [(1500, 330, 0, 1), (1500, 270, 135, 1), (3000, 30, 270, 0),
              (3000, 30, 135, 0), (3000, 240, 135, 1)]
    starts += [(d, ang, psi, 0) for d in (1500, 3000) for ang in range(0, 360, 60)
               for psi in range(0, 360, 90)]
    for d, ang, psi, seed in starts:
        a = math.radians(ang)
        t = _fly_goto_noisy(ctx, 30000 + d * math.cos(a), 30000 + d * math.sin(a),
                            math.radians(psi), seed)
        assert t < 300.0, (d, ang, psi, seed, t)
