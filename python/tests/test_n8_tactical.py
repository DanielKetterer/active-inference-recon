"""N8 batch 2: tactical expected free energy, the four agents and the
encounter runner. Includes N8 spec test 2: the intent information gain is
exactly 0 for plans that put the intruder out of view."""

import math

import numpy as np
import pytest

from aircraft.guidance_height import GuidanceWithHeight, HeightState
from config import Config
from estimation.traffic_imm import (TrafficIMM, kalman_update, mode_dynamics, to_position,
                                    transition_matrix)
from sim.encounter import fly
from tactical.agent import MODES
from tactical.planner import (AGENTS, CONTINUE, CLIMB, FAST, HARD_LEFT, LEFT, NAMES, RIGHT, Reference,
                              TacticalPlanner, Tree, command, in_view, rule_based)
from world.traffic import Intruder, STRAIGHT

CFG = Config()
V, H0 = CFG.airframe.v_cruise, CFG.atmosphere.altitude
REF = Reference(0.0, 0.0, 0.0, H0, V)
S0 = HeightState(0.0, 0.0, V, 0.0, 0.0, h=H0)


def track(pos, vel, mu=(0.25, 0.25, 0.25, 0.25), pos_std=60.0, vel_std=8.0):
    f = TrafficIMM(np.array(pos, float) + (0, 0, H0), np.eye(3) * pos_std ** 2, cfg=CFG)
    f.m[:, 3:5], f.mu = vel, np.array(mu, float)
    f.P[:, 3:5, 3:5], f.P[:, 5, 5] = np.eye(2) * vel_std ** 2, 1.0
    return f


@pytest.fixture(scope="module")
def planner():
    return TacticalPlanner(CFG)


@pytest.fixture(scope="module")
def tree(planner):
    return Tree(planner.g, S0, REF)


def _own(tree, i):
    """A plan's positions and heading at seconds 1 to 30."""
    return np.concatenate([tr[tree.node[k][i]] for k, tr in enumerate(tree.track)])


# ------------------------------------------------------------- spec test 2
@pytest.mark.parametrize("pos,vel", [((-4000.0, 0.0, 0.0), (60.0, 0.0)),      # behind
                                     ((0.0, 14000.0, 0.0), (103.0, 0.0))])    # out of range
def test_information_is_exactly_zero_out_of_view(planner, tree, pos, vel):
    f = track(pos, vel)
    info = planner.information(tree, f)
    # independent: far more held futures than the planner uses, every second
    rng, (F, Q) = np.random.default_rng(5), mode_dynamics(CFG, 1.0)
    pts = []
    for j in range(4):
        x = f.m[j] + rng.normal(size=(400, 6)) @ np.linalg.cholesky(f.P[j]).T
        LQ = np.linalg.cholesky(Q[j] + 1e-9 * np.eye(6))
        path = []
        for _ in range(30):
            x = x @ F[j].T + rng.normal(size=x.shape) @ LQ.T
            path.append(x[:, :3])
        pts.append(np.array(path))
    pts = np.concatenate(pts, 1)                                         # (30, 1600, 3)
    never = []
    for i in range(len(tree.plans)):
        o = _own(tree, i)
        d = pts - o[:, None, :3]
        never.append(not in_view(CFG, d[..., 0], d[..., 1], d[..., 2], o[:, None, 3]).any())
    never = np.array(never)
    assert never.sum() > 50 and never[0]                                 # `continue` among them
    assert np.all(info[never] == 0.0)
    if (~never).sum() > 50:
        assert info[~never].max() > 0.5                                  # looking does pay


def test_information_cannot_exceed_what_is_unknown(planner, tree):
    for mu in ((0.25, 0.25, 0.25, 0.25), (0.7, 0.1, 0.1, 0.1), (0.997, 0.001, 0.001, 0.001)):
        info = planner.information(tree, track((5000, 1000, 0), (-60, 0), mu))
        H = -sum(p * math.log(p) for p in mu)
        assert info.min() >= 0.0 and info.max() <= H + 0.02
        assert info.max() > 0.5 * H


def test_information_matches_what_the_tracker_would_learn(planner, tree):
    """The slow answer: simulate returns each second, run one Kalman filter per
    held intent, and average the drop in entropy."""
    f, rng = track((500, 4600, 0), (0, -88), vel_std=20.0), np.random.default_rng(0)
    info = planner.information(tree, f)
    F, Q = mode_dynamics(CFG, 1.0)
    LQ, LP = np.linalg.cholesky(Q + 1e-9 * np.eye(6)), np.linalg.cholesky(f.P)
    sn, order, err = CFG.sensors, np.argsort(info), []
    # plan 0, `continue`, sees the intruder for only part of a segment
    for i in [0, *order[np.linspace(0, len(order) - 1, 6).astype(int)]]:
        own, H = _own(tree, i), []
        for _ in range(200):
            j = rng.integers(4)
            x, m, P, ll = f.m[j] + LP[j] @ rng.normal(size=6), f.m.copy(), f.P.copy(), np.zeros(4)
            for o in own:
                x = F[j] @ x + LQ[j] @ rng.normal(size=6)
                m, P = np.einsum("jab,jb->ja", F, m), F @ P @ np.swapaxes(F, 1, 2) + Q
                d = x[:3] - o[:3]
                r = np.linalg.norm(d)
                if in_view(CFG, *d, o[3]) and rng.random() < 0.99 - 0.49 * r / sn.traffic_max_range:
                    z, R = to_position(CFG, dict(
                        range=r + rng.normal() * sn.traffic_range_std,
                        bearing=math.atan2(d[1], d[0]) + rng.normal() * sn.traffic_bearing_std,
                        elevation=math.asin(d[2] / r) + rng.normal() * sn.traffic_elevation_std),
                        o[:3], 0.0)
                    m, P, l1 = kalman_update(m, P, z, R)
                    ll += l1
            p = np.exp(ll - ll.max())
            p /= p.sum()
            H.append(-(p * np.log(np.maximum(p, 1e-300))).sum())
        err.append(info[i] - (math.log(4) - np.mean(H)))
    assert np.abs(err).mean() < 0.2 and np.abs(err).max() < 0.4
    assert abs(err[-1]) < 0.1                                            # in view throughout
    assert abs(err[0]) < 0.25                                            # in view for a while


# ------------------------------------------------------------- risk
def test_futures_have_the_trackers_own_predicted_spread(planner):
    f = track((5000, 1000, 0), (-60, 10), (0.4, 0.3, 0.1, 0.2))
    fut = planner.futures(f)
    g = track((5000, 1000, 0), (-60, 10), (0.4, 0.3, 0.1, 0.2))
    for _ in range(10):
        g.predict(1.0)
    m, P = g.moments()
    S = len(fut)
    # certain now, but it will switch: half a minute on, that dominates
    sure = (1 - 3e-6, 1e-6, 1e-6, 1e-6)
    a, b = planner.futures(track((5000, 0, 0), (-60, 0), sure)), track((5000, 0, 0), (-60, 0), sure)
    for _ in range(30):
        b.predict(1.0)
    assert np.allclose(a[:, 30, :2].std(0), np.sqrt(np.diag(b.moments()[1])[:2]), rtol=0.2)
    assert np.all(np.abs(fut[:, 10].mean(0) - m[:3]) < 4 * np.sqrt(np.diag(P)[:3] / S))
    assert np.allclose(fut[:, 10].std(0), np.sqrt(np.diag(P)[:3]), rtol=0.25)


def test_loss_probability_by_counting(planner, tree):
    f = track((6000, 0, 0), (-90, 0))
    fut, p = planner.futures(f), None
    p = planner.p_loss(tree, S0, fut)
    for i in (0, 100, 300, 700):
        own, n = _own(tree, i), 0
        for z in fut:
            n += any(math.hypot(o[0] - q[0], o[1] - q[1]) < 2000 and abs(o[2] - q[2]) < 150
                     for o, q in zip(own, z[1:]))
        assert p[i] == pytest.approx(n / len(fut), abs=1e-12)


def test_likeliest_intent_agent_is_blind_to_the_second_likeliest(planner):
    """Straight is safe and likeliest; a left turn, nearly as likely, is not."""
    f = track((2500.0, 3200.0, 0.0), (103.0, 0.0), (0.4, 0.0, 0.35, 0.25))
    full = planner.evaluate(S0, REF, [f], "no_info")
    mli = planner.evaluate(S0, REF, [f], "mli")
    assert mli["p_loss"][0] < 0.02 < 0.1 < full["p_loss"][0]


def test_terms_and_agents_differ_only_where_they_should(planner):
    f = track((6000, 0, 0), (-90, 0))
    r = {a: planner.evaluate(S0, REF, [f], a, stake=10.0) for a in AGENTS}
    assert np.allclose(r["full"]["terms"]["loss"], 0.6 * 60.0 * r["full"]["p_loss"])
    for t in ("loss", "deviation", "fuel"):
        assert np.array_equal(r["full"]["terms"][t], r["no_info"]["terms"][t])
    assert np.all(r["no_info"]["terms"]["information"] == 0) and r["full"]["terms"]["information"].min() < 0
    assert np.allclose(r["full"]["G"], sum(r["full"]["terms"].values()))
    with pytest.raises(ValueError):
        planner.evaluate(S0, REF, [f], "Full")


# ------------------------------------------------------------- plans and costs
def test_a_plan_is_the_flight_it_describes(tree):
    g, i = GuidanceWithHeight(CFG), 411
    s, rows = S0, []
    for p in tree.plans[i]:
        for k in range(20):
            phi, Vc, h = command(p, s, REF, CFG)
            s, _ = g.step(s, phi, Vc, (0.0, 0.0), 0.5, h_c=h)
            if k % 2:
                rows.append((s.x, s.y, s.h, s.psi))
    assert np.array_equal(np.array(rows), _own(tree, i))


def test_plans_the_aircraft_cannot_fly_are_not_offered(planner, tree):
    slow = HeightState(0.0, 0.0, 80.0, 0.0, 0.0, h=H0)
    t = Tree(planner.g, slow, REF)
    assert 0 < len(t.plans) < len(tree.plans) <= 9 ** 3
    assert not (t.plans[:, 0] == HARD_LEFT).any()


def test_with_nothing_to_avoid_every_agent_keeps_to_the_path(planner):
    """No plan may look cheap by borrowing height, speed or distance."""
    for a in AGENTS:
        for tracks in ([], [track((3000, 8000, 0), (100, 0))]):
            prim, r = planner.decide(S0, REF, tracks, a)
            assert NAMES[prim] == "continue"
    assert r["terms"]["fuel"].min() == 0.0 and r["terms"]["deviation"][0] < 1e-6


def test_climb_is_a_level_not_a_ladder():
    s = HeightState(0.0, 0.0, V, 0.0, 0.0, h=H0 + 180.0)
    assert command(CLIMB, s, REF, CFG)[2] == H0 + 200.0
    assert command(FAST, s, REF, CFG)[1] == V + CFG.tactical.speed_step


def test_habit_breaks_near_ties_only(planner):
    f = track((6000, 0, 0), (-90, 0))
    free, r = planner.decide(S0, REF, [f], "no_info")
    order = np.argsort([r["G"][r["plans"][:, 0] == p].min() for p in range(9)])
    best, worst = int(order[0]), int(order[-1])
    assert free == best
    assert planner.decide(S0, REF, [f], "no_info", flying=worst)[0] != worst


# ------------------------------------------------------------- the rule and the runner
def test_rule_turns_away_from_the_near_side_and_holds_its_choice():
    near_left, near_right = track((3000, 1500, 0), (-90, 0)), track((3000, -1500, 0), (-90, 0))
    assert rule_based(S0, REF, [near_left], CFG) == (RIGHT, -1)
    assert rule_based(S0, REF, [near_right], CFG) == (LEFT, 1)
    assert rule_based(S0, REF, [near_left], CFG, turning=1) == (LEFT, 1)
    for f in (track((3000, 1500, 0), (200, 0)), track((7000, 0, 0), (-90, 0))):  # opening, far
        assert rule_based(S0, REF, [f], CFG, turning=1) == (CONTINUE, 0)


def _intruder(pos, psi, speed=90.0):
    a = Intruder((*pos, H0), psi, speed, H0, np.random.default_rng(0), CFG, STRAIGHT)
    a.left = 1e9
    return a


@pytest.mark.parametrize("mode", MODES)
def test_an_unseen_intruder_changes_nothing(mode):
    """Agents act on returns, never on the truth: one is closing from behind."""
    r = fly(_intruder((-3500.0, 0.0), 0.0, 125.0), mode, CFG, seed=3, duration=20.0, log=True)
    assert {v["prim"] for v in r["log"]} == {CONTINUE}
    assert r["deviation"] < 20.0


def test_runner_reports_the_loss_it_flew_into():
    """The rule turns too late head-on; an intruder abeam and parallel is safe."""
    hit = fly(_intruder((4500.0, 0.0), math.pi), "rule", CFG, seed=1, duration=40.0)
    safe = fly(_intruder((0.0, 7000.0), 0.0, V), "rule", CFG, seed=1, duration=40.0)
    assert hit["lost"] and hit["closest"] < 1.0
    assert not safe["lost"] and safe["closest"] > 3.0 and abs(safe["extra_fuel"]) < 0.05
    again = fly(_intruder((4500.0, 0.0), math.pi), "rule", CFG, seed=1, duration=40.0)
    assert {k: v for k, v in again.items() if k != "wall"} == {k: v for k, v in hit.items() if k != "wall"}
