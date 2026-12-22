"""N8 batch 1: simulated traffic, the encounter set, traffic by region, and
the tracker on that traffic (proposed rulings bx, by; bi, bk, bl, bs)."""

import math

import numpy as np
import pytest

from aircraft.guidance3dof import Guidance3DOF, State3
from config import Config
from estimation.traffic_imm import Tracks, to_position
from sensors import Truth
from sensors.traffic import TrafficSensor
from world.traffic import (Encounter, Intruder, TrafficField, encounter, encounter_group, separation_lost,
                           LEFT, RIGHT, STRAIGHT, VERTICAL)

CFG = Config()
V, H0 = CFG.airframe.v_cruise, CFG.atmosphere.altitude


@pytest.fixture(scope="module")
def members():
    return [encounter(s, CFG) for s in range(200)]


# --------------------------------------------------------------- the intruder
def test_intents_last_the_minimum_dwell_and_the_stated_mean():
    a = Intruder((0, 0, H0), 0.0, 90.0, H0, np.random.default_rng(0), CFG)
    for _ in range(400_000):
        a.step(0.1)
    t, m = np.array([v[0] for v in a.log]), np.array([v[1] for v in a.log])
    dwell = np.diff(t)
    assert dwell.min() >= CFG.tactical.intent_dwell_min - 1e-6
    assert dwell.mean() == pytest.approx(CFG.encounters.dwell_mean, rel=0.08)
    assert np.all(np.diff(m) != 0)                             # a switch is a change
    assert np.bincount(m, minlength=4).min() > 0.2 * len(m)
    assert abs(a.pos[2] - H0) < 2 * CFG.encounters.altitude_band


@pytest.mark.parametrize("intent,climb", [(STRAIGHT, None), (LEFT, None), (RIGHT, None),
                                          (VERTICAL, 1), (VERTICAL, -1)])
def test_an_intruder_flies_the_intent_it_holds(intent, climb):
    a = Intruder((0, 0, H0), 0.4, 90.0, H0, np.random.default_rng(1), CFG, intent, climb)
    for _ in range(190):
        a.step(0.1)                                            # 19 s: inside the dwell
    turned = {LEFT: 1, RIGHT: -1}.get(intent, 0) * 19 * math.radians(3)
    assert a.psi - 0.4 == pytest.approx(turned, abs=1e-9)
    assert np.hypot(*a.pos[:2]) == pytest.approx(
        90 * 19 if not turned else 2 * 90 / math.radians(3) * math.sin(abs(turned) / 2), rel=1e-3)
    climbed = (climb or 0) * 10.0 * (19 - 3 * (1 - math.exp(-19 / 3)))
    assert a.pos[2] - H0 == pytest.approx(climbed, abs=0.5)


# ----------------------------------------------------------- the encounter set
def _held_course_losses(e):
    """Whether each of the five held futures loses separation, by stepping the
    intruder itself. Shares no code with the generator's closed forms."""
    out = {}
    for intent, climb in ((STRAIGHT, None), (LEFT, None), (RIGHT, None), (VERTICAL, 1),
                          (VERTICAL, -1)):
        a = e.intruder(CFG)
        a._enter(intent, climb)
        a.left, first = 1e9, math.inf
        for k in range(1, 601):
            a.step(0.1)
            if separation_lost(CFG, a.pos - np.array([V * 0.1 * k, 0.0, H0])):
                first = 0.1 * k
                break
        out[intent, climb] = first
    return out


def test_the_outcome_hangs_on_the_intent(members):
    """Ruling bk, member by member: holding course is safe for some intents and
    not for others, and never lost before a choice can be made."""
    lo, hi = CFG.encounters.loss_share
    for e in members[:60]:
        first = _held_course_losses(e)
        share = sum((0.125 if k[0] == VERTICAL else 0.25) * math.isfinite(v)
                    for k, v in first.items())
        # a loss lasting under the generator's 0.5 s step may differ by one intent
        assert lo - 0.13 <= share <= hi + 0.13 and 0 < share < 1
        assert min(first.values()) >= CFG.encounters.first_loss_min - 0.6
    assert np.mean([e.loss_share for e in members]) == pytest.approx(0.5, abs=0.05)


def test_every_member_starts_in_view_and_repeats(members):
    for e in members:
        assert np.linalg.norm(e.pos) <= CFG.sensors.traffic_max_range
        assert abs(math.atan2(e.pos[1], e.pos[0])) <= CFG.sensors.traffic_half_fov
    assert encounter(17, CFG) == members[17]
    assert len({e.pos for e in members}) == 200


def test_half_are_forced_by_what_the_aircraft_would_see(members):
    """Ruling bs. The label against a flown turn: the 3-DOF aircraft banks away
    and the sensor's own field of regard decides."""
    assert [e.forced for e in members] == [i % 2 == 0 for i in range(200)]
    g, agree = Guidance3DOF(CFG), []
    for e in members[:80]:
        s, a = State3(0.0, 0.0, V, 0.0, 0.0, 900.0), e.intruder(CFG)
        a._enter(STRAIGHT)
        a.left, blind = 1e9, False
        side = -1.0 if e.pos[1] >= 0 else 1.0
        for _ in range(300):
            s, _ = g.step(s, side * CFG.limits.bank_standard, V, (0.0, 0.0), 0.1)
            a.step(0.1)
            off = math.atan2(a.pos[1] - s.y, a.pos[0] - s.x) - s.psi
            blind |= abs((off + math.pi) % (2 * math.pi) - math.pi) > CFG.sensors.traffic_half_fov
        agree.append(blind == e.forced)
    assert np.mean(agree) >= 0.95                              # the roll-in is not modelled


def test_an_encounter_keeps_its_geometry_when_placed_in_a_mission(members):
    e = members[3]
    a, b = e.intruder(CFG), e.intruder(CFG, (5000.0, -2000.0), 1.1)
    for _ in range(700):
        a.step(0.1)
        b.step(0.1)
    d = b.pos[:2] - np.array([5000.0, -2000.0])
    c, s = math.cos(-1.1), math.sin(-1.1)
    assert [c * d[0] - s * d[1], s * d[0] + c * d[1], b.pos[2]] == pytest.approx(a.pos, abs=1e-6)


# ---------------------------------------------------------- traffic by region
def _fly_field(seed, path, T, dt=1.0):
    f, seen = TrafficField(seed, 60000.0, CFG), 0
    for k in range(int(T / dt)):
        x, y = path(k * dt)
        f.step(dt, k * dt, x, y, 0.0, H0)
        seen = max(seen, len(f.live))
    return f, seen


def test_encounters_arrive_at_the_regions_rate_and_at_most_three_at_once():
    """Ruling bi. Hours parked in one busy and one quiet region."""
    hours = 60
    for busy in (True, False):
        n = 0
        for seed in range(6):
            f = TrafficField(seed, 60000.0, CFG)
            r = int(np.flatnonzero(f.busy == busy)[0])
            xy = ((r % 3 + 0.5) * 20000.0, (r // 3 + 0.5) * 20000.0)
            assert f.region(*xy) == r and f.busy.sum() == CFG.encounters.busy_regions
            g, most = _fly_field(seed, lambda t: xy, hours / 6 * 3600.0)
            n += g.count
            assert most <= CFG.scenario.intruders[1]
        mean = hours * (CFG.encounters.rate_busy if busy else 1.0)
        assert abs(n - mean) < 4 * math.sqrt(mean) + 0.15 * mean   # the cap blocks a few


def test_two_arms_meet_the_same_traffic_until_they_part():
    a, _ = _fly_field(1, lambda t: (30000.0, 30000.0), 7200.0)
    b, _ = _fly_field(1, lambda t: (30000.0, 30000.0) if t < 3600 else (5000.0, 5000.0), 7200.0)
    first = [v for v in a.arrivals if v[0] < 3600]
    assert first and first == [v for v in b.arrivals if v[0] < 3600]


# ------------------------------------------------------- the tracker on traffic
def _tracked(e, seed, T=60, turn_at=None):
    """Fly one encounter past the sensor. Returns per-second rows of (number of
    tracks, position error, its normalized square) and the tracks."""
    sensor, tracks, a = TrafficSensor(CFG, np.random.default_rng(seed)), Tracks(CFG), e.intruder(CFG)
    rows = []
    for k in range(T * 10):
        t = 0.1 * k
        own, psi = np.array([V * t, 0.0, H0]), 0.0 if turn_at is None or t < turn_at else math.pi
        if k % 10 == 0:
            got = sensor.read(Truth(t=t, x=own[0], y=own[1], V=V, psi=psi, phi=0.0,
                                    ground_velocity=np.zeros(2), h=own[2],
                                    intruders=[(0, a.pos.copy(), a.velocity)]))
            tracks.observe(t, got, own, psi)
            if tracks.live:
                m, P = next(iter(tracks.live.values())).moments()
                d = a.pos - m[:3]
                rows.append((len(tracks.live), np.linalg.norm(d), d @ np.linalg.solve(P[:3, :3], d)))
        a.step(0.1)
    return np.array(rows), tracks


def test_one_intruder_makes_one_honest_track(members):
    """The truth switches after a dwell and climbs with a lag; the tracker's
    model has neither. It must still hold one track and not be overconfident."""
    R = [_tracked(e, i) [0] for i, e in enumerate(members[:60])]
    late = np.concatenate([r[10:] for r in R])
    assert np.mean(late[:, 0] == 1) > 0.98
    assert np.median(late[:, 1]) < 100.0
    assert late[:, 2].mean() < 4.0                             # 3 if the model were exact


def test_a_track_out_of_view_is_carried_then_dropped(members):
    e = next(e for e in members if abs(math.atan2(e.pos[1], e.pos[0])) < 0.5)
    rows, tracks = _tracked(e, 0, T=25, turn_at=10.0)          # nose turned right round at 10 s
    assert len(tracks.live) == 1
    f = next(iter(tracks.live.values()))
    assert math.sqrt(np.trace(f.moments()[1][:3, :3])) > 300.0
    _, tracks = _tracked(e, 0, T=10 + int(CFG.traffic.drop_after) + 3, turn_at=10.0)
    assert not tracks.live


def test_two_intruders_keep_two_tracks():
    tr, own = Tracks(CFG), np.zeros(3)
    at = lambda k: (np.array([5000.0 - 80 * k, 1500.0, 0.0]), np.array([5000.0, -1500.0 + 40 * k, 0.0]))
    for k in range(20):
        rets = [{"range": np.linalg.norm(p), "bearing": math.atan2(p[1], p[0]), "elevation": 0.0}
                for p in at(k)]
        tr.observe(float(k), rets[::-1] if k % 2 else rets, own, 0.0)
    assert sorted(tr.live) == [0, 1]
    for i, p in enumerate(at(19)):
        assert np.linalg.norm(tr.live[i].moments()[0][:3] - p) < 60.0


def test_heading_doubt_widens_a_return_across_not_along():
    ret = {"range": 5000.0, "bearing": 0.0, "elevation": 0.0}
    a, b = (to_position(CFG, ret, np.zeros(3), 0.0, s)[1] for s in (0.0, math.radians(1.5)))
    assert b[0, 0] == pytest.approx(a[0, 0]) and b[2, 2] == pytest.approx(a[2, 2])
    assert math.sqrt(b[1, 1]) == pytest.approx(5000 * math.radians(math.hypot(1, 1.5)), rel=1e-6)


def test_the_ordinary_set_drops_only_the_hangs_on_intent_rule():
    """The diagnostic set (bz): same starts and limits, any loss share."""
    E = [encounter(s, CFG, ordinary=True) for s in range(200)]
    share = np.array([e.loss_share for e in E])
    lo, hi = CFG.encounters.loss_share
    assert np.mean((share >= lo) & (share <= hi)) < 0.5
    assert all(np.linalg.norm(e.pos) <= CFG.sensors.traffic_max_range for e in E)
    assert all(min(_held_course_losses(e).values()) >= CFG.encounters.first_loss_min - 0.6
               for e in E[:40])
    assert encounter(5, CFG, ordinary=True) == E[5] != encounter(5, CFG)


def test_the_scored_set_adds_companions_and_keeps_the_first_intruder():
    """Ruling ck: two or three intruders, the first with its seed's label."""
    G = [encounter_group(s, CFG) for s in range(60)]
    assert {len(g) for g in G} == {2, 3} and 0.3 < np.mean([len(g) == 3 for g in G]) < 0.7
    lo, hi = CFG.encounters.loss_share
    for s, g in enumerate(G):
        assert g[0] == encounter(s, CFG) and g[0].forced == (s % 2 == 0)
        assert all(lo <= e.loss_share <= hi for e in g)
        assert len({e.pos for e in g}) == len(g) and len({e.stream for e in g}) == len(g)


def test_a_loss_with_any_intruder_counts():
    from sim.encounter import fly
    from world.traffic import Intruder
    def at(x, y, psi):
        a = Intruder((x, y, H0), psi, 90.0, H0, np.random.default_rng(0), CFG, STRAIGHT)
        a.left = 1e9
        return a
    far, hit = (0.0, 9000.0, 0.0), (4500.0, 0.0, math.pi)
    assert fly([at(*far), at(*hit)], "rule", CFG, seed=1, duration=30.0)["lost"]
    assert not fly([at(*far)], "rule", CFG, seed=1, duration=30.0)["lost"]
