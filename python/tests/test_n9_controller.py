"""N9 batch 2: the reflex controller, its look-ups and the hazard events
(model sec. 5.4, 8; rulings ct to cx)."""

import dataclasses
import math

import numpy as np
import pytest

from aircraft.maneuvers import REPERTOIRE
from config import Config
from reflex.conflict import ConflictBelief, inside
from reflex.controller import ConflictReflex, ShearReflex, ShearTable, Switch, engage_level, precision
from reflex.funnels import FunnelGrid, climb_rate, fly_from, lead_in
from reflex.shear import ShearBelief
from sim.approach import ApproachFlight, approach_speed, fly_approach
from sim.reflex_flight import Aircraft, fly_conflict
from world.hazards import LEAD_IN, conflict_event, volumes

CFG = Config()


@pytest.fixture(scope="module")
def grid():
    return FunnelGrid(CFG)


# ------------------------------------------------------------ who flies
def test_precision_is_a_threshold():
    r = CFG.reflex
    for theta in (0.01, 0.05, 0.1):
        level = engage_level(CFG, theta)
        assert precision(CFG, level * 1.001, theta) > r.pi_tactical > precision(CFG, level * 0.999, theta)
        assert precision(CFG, theta / 2, theta) == r.pi_0
    assert engage_level(CFG, 0.05) == pytest.approx(0.05 * math.e ** 2)


def _drive(sw, trace, detected=None):
    """Run a Switch on a trace of P, as the reflexes do. Returns the engagements."""
    for k, p in enumerate(trace):
        d = bool(detected is not None and detected[k])
        if sw.flying:
            if sw.may_release(p, d):
                sw.release(k * 0.02)
        elif sw.wants(k * 0.02, p, d):
            sw.engage(k * 0.02, "pull_up", "x")
    return len(sw.events)


def test_hysteresis_stops_chatter():
    """A P that hovers around the engaging level engages once; with one threshold
    for both ways it would flip many times."""
    level = engage_level(CFG, 0.05)
    p = level * np.exp(0.3 * np.random.default_rng(0).standard_normal(400))
    assert _drive(Switch("full", CFG), p) == 1
    one = Config()
    one.reflex = dataclasses.replace(one.reflex, release_ratio=1.0)
    assert _drive(Switch("full", one), p) > 50


def test_a_detected_hazard_does_not_chatter_either():
    """P just around the releasing level with a detection that comes and goes."""
    low = CFG.reflex.release_ratio * engage_level(CFG, 0.05)
    p = low * np.exp(0.3 * np.random.default_rng(1).standard_normal(400))
    seen = np.repeat(np.arange(8) % 2 == 0, 50)
    assert _drive(Switch("detect", CFG), p, seen) == 1
    # it keeps hold for as long as the hazard is detected, whatever P says
    sw = Switch("detect", CFG)
    assert _drive(sw, np.zeros(60), np.arange(60) < 40) == 1 and sw.events[0]["end"] == pytest.approx(0.8)
    # a much later detection is a new event
    sw = Switch("detect", CFG)
    late = np.r_[np.ones(50, bool), np.zeros(600, bool), np.ones(50, bool)]
    assert _drive(sw, 0.0 * late, late) == 2


def test_agents_differ_only_in_what_triggers_them():
    level = engage_level(CFG, 0.05)
    want = {("full", 2 * level, False): "inferred", ("full", 0.0, True): "detected", ("full", 0.0, False): None,
            ("detect", 2 * level, False): None, ("detect", 0.0, True): "detected",
            ("none", 1.0, True): None}
    for (agent, p, d), cause in want.items():
        assert Switch(agent, CFG).wants(0.0, p, d) == cause, (agent, p, d)


# ------------------------------------------------------------ the look-up
@pytest.mark.parametrize("bank, rise", [(-35.0, 120.0), (30.0, -150.0)])
def test_look_up_knows_the_state_it_starts_in(grid, bank, rise):
    """Fresh flights from a banked climb or descent, against the look-up and against
    funnels that assume level flight. The left bank also tests the mirroring."""
    import copy
    state = lead_in(CFG, 4100.0, 97.0, math.radians(bank), rise, 24, 4242)
    aware = grid.at(4100.0, 97.0, math.radians(bank), climb_rate(state[4]))[0]
    level = grid.at(4100.0, 97.0)[0]
    better = []
    for name in ("break_left", "break_right", "pull_up", "descend"):
        t, tr = fly_from(CFG, name, copy.deepcopy(state), T=6.0)
        a, k = REPERTOIRE.index(name), int(np.argmin(np.abs(t - 6.0)))
        err = [np.linalg.norm(tr[k].mean(0) - g[a, k]) for g in (aware, level)]
        assert err[0] < 40.0, (name, err)
        better.append(err[0] < 0.5 * err[1])
    assert all(better)


def _own(pos=(0.0, 0.0, 6096.0), **kw):
    return dict(dict(pos=np.array(pos), psi=0.0, V=102.8, mass=3853.0, bank=0.0, turn=0.0, climb=0.0,
                     level=6096.0), **kw)


class _Fixed:
    """Tracks holding one hand-made track."""

    def __init__(self, m, sd=(20, 20, 15, 2, 2, 0.5), mu=(0.97, 0.01, 0.01, 0.01)):
        from estimation.traffic_imm import TrafficIMM
        f = TrafficIMM(np.zeros(3), np.eye(3), cfg=CFG)
        f.m, f.P = np.repeat(np.array(m, float)[None], 4, 0), np.repeat(np.diag(np.array(sd, float) ** 2)[None], 4, 0)
        f.mu = np.array(mu)
        self.live = {0: f}


@pytest.mark.parametrize("dz, away", [(90.0, "down"), (-90.0, "up")])
def test_it_goes_the_way_that_clears(grid, dz, away):
    """Head on, 180 m/s closing, a little above or below: go the other way."""
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([1900.0, 0.0, 6096.0 + dz, -80.0, 0.0, 0.0]))
    name = rx.act(0.0, _own())
    assert name in (("descend",) if away == "down" else ("pull_up", "shear_escape"))
    G = dict(zip(rx.here.names, rx.G))
    assert G[name] == min(G.values())


def test_it_holds_until_the_traffic_has_passed(grid):
    """Same low P: kept while the traffic is still coming, given back once it is past;
    at the end of a funnel the next maneuver belongs to the same activation."""
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([1750.0, 0.0, 6186.0, -80.0, 0.0, 0.0]))
    assert rx.act(0.0, _own()) == "descend"
    low = _own((0.0, 0.0, 5700.0))
    assert rx.act(1.0, low) == "descend" and rx.p < 0.01
    assert rx.act(1.9, _own((0.0, 0.0, 6096.0))) == "descend" and rx.p > 0.5
    rx.observe(1.9, [], _Fixed([-300.0, 0.0, 6186.0, -80.0, 0.0, 0.0]))
    assert rx.act(1.9, low) is None and len(rx.switch.events) == 1
    # traffic that is coming but will miss by miles does not hold it
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([1750.0, 4000.0, 6186.0, -80.0, 0.0, 0.0]))
    assert not rx.approaching(_own())
    # a hazard that outlasts the first maneuver
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([1750.0, 0.0, 6186.0, -80.0, 0.0, 0.0]))
    rx.act(0.0, _own())
    rx.observe(10.0, [], _Fixed([1750.0, 0.0, 6186.0, -80.0, 0.0, 0.0]))
    assert rx.act(10.0, _own()) is not None
    assert len(rx.switch.events) == 1 and len(rx.switch.events[0]["then"]) == 1


def test_a_climb_ends_while_there_is_speed_to_level_off(grid):
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([1900.0, 0.0, 6006.0, -80.0, 0.0, 0.0]))
    assert rx.act(0.0, _own()) == "pull_up"
    margin = rx.slowest - CFG.reflex.climb_reserve
    assert margin == pytest.approx(67.03, abs=0.05)                    # 1.2 stall, closure mass, 20,000 ft
    assert rx.act(1.0, _own(V=rx.slowest + 2.0, climb=15.0)) == "pull_up"
    rx.observe(1.5, [], _Fixed([1500.0, 0.0, 6006.0, -80.0, 0.0, 0.0]))
    assert rx.act(1.5, _own(V=rx.slowest - 1.0, climb=15.0)) not in ("pull_up", "shear_escape")
    slow = ConflictReflex("full", CFG, 0, grid=grid)                   # nor is one begun from there
    slow.observe(0.0, [], _Fixed([1700.0, 0.0, 6006.0, -80.0, 0.0, 0.0]))
    assert slow.act(0.0, _own(V=71.0)) not in ("pull_up", "shear_escape")


@pytest.mark.slow
def test_a_dodge_keeps_the_stall_margin(grid):
    """The pilot's slowest climb: 62 m/s before the rule above, under the 67 m/s margin."""
    r = fly_conflict(conflict_event(90008, 10.0, cfg=CFG), "full", CFG, grid=grid)
    assert r["events"][0]["maneuver"] == "pull_up" and not r["breach"] and r["low_V"] > 67.1


def test_no_engagement_when_nothing_beats_going_on(grid):
    """Traffic already on top of the aircraft: P is 1 whatever it does."""
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([200.0, 0.0, 6096.0, -100.0, 0.0, 0.0]))
    assert rx.act(0.0, _own()) is None and rx.p > 0.99


def test_the_reactive_agent_has_no_veto(grid):
    """Traffic detected that will pass well clear: detection-only leaves it alone, the
    reactive agent dodges it, once."""
    for agent, moves in (("detect", False), ("react", True)):
        rx = ConflictReflex(agent, CFG, 0, grid=grid)
        for r in (1450.0, 1300.0):
            rx.observe(0.0, [dict(range=r, bearing=0.0, elevation=0.0)], _Fixed([1300.0, 1400.0, 6096.0, -60.0, 0.0, 0.0]))
        assert rx.detected and bool(rx.act(0.0, _own())) == moves and rx.p < 0.01
        assert rx.switch.flying != "continue"
        if moves:
            rx.switch.release(1.0)
            assert rx.act(2.0, _own()) is None


def test_a_turn_that_can_simply_stop_is_no_emergency(grid):
    """Turning toward traffic that level flight would most likely clear."""
    rx = ConflictReflex("full", CFG, 0, grid=grid)
    rx.observe(0.0, [], _Fixed([900.0, 1350.0, 6096.0, 0.0, -60.0, 0.0], sd=(60, 60, 15, 6, 6, 0.5)))
    turning = _own(turn=0.09, bank=-math.radians(43))
    assert rx.act(0.0, turning) is None
    assert 0.01 < rx.p < 0.25 and rx.risk_of_holding(0.0, turning) > 0.9


# ------------------------------------------------------------ the hazard events
def test_events_do_what_they_are_labelled():
    """On a held course at truth: hazards enter the volume at their entry time,
    converging traffic only; passing traffic never enters."""
    for hazard in (True, False):
        for seed in range(12):
            for onset in (5.0, 12.0):
                e = conflict_event(seed, onset, hazard, CFG)
                a, V, first, near = e.intruder(CFG, 0.0), CFG.airframe.v_cruise, None, math.inf
                for k in range(round((e.entry + 9.0) / 0.02)):
                    d = float(volumes(CFG, a.pos - (V * 0.02 * k, 0.0, 0.0)))
                    near = min(near, d)
                    if first is None and d < 1:
                        first = 0.02 * k
                    a.step(0.02)
                if hazard:
                    assert first == pytest.approx(e.entry, abs=0.25) and near < 0.75
                else:
                    assert first is None and 1.0 < near < 3.1


def test_same_traffic_picked_up_earlier_or_later():
    a, b = conflict_event(3, 6.0, cfg=CFG), conflict_event(3, 8.0, cfg=CFG)
    assert (a.speed, a.intent, a.nearest) == (b.speed, b.intent, b.nearest) and b.entry - a.entry == 2.0


# ------------------------------------------------------------ the encounter
@pytest.mark.slow
def test_control_passes_and_comes_back(grid):
    """While a maneuver flies the tactical level's command does not, the tracks go
    on learning, and on release the tactical level decides at once."""
    e = conflict_event(90004, 10.0, cfg=CFG)
    r = fly_conflict(e, "full", CFG, log=True, grid=grid)
    ev = r["events"][0]
    rows = [q for q in r["log"] if ev["start"] + 0.1 < q["t"] < ev["end"] - 0.1]
    assert rows and all(q["flying"] in (ev["maneuver"], *ev["then"]) for q in rows)
    assert len({q["prim"] for q in rows}) == 1                         # no tactical decision meanwhile
    assert len({tuple(q["mu"]) for q in rows}) >= int(ev["end"] - ev["start"]) - 1
    before = [q for q in r["log"] if q["t"] < LEAD_IN]
    assert all(q["mu"] is None and q["p"] == 0.0 for q in before)     # nothing known before pick-up


@pytest.mark.slow
def test_inferred_dodge(grid):
    """Spec test 2, the fixture: the full reflex escapes; detection-only fires, too late."""
    e = conflict_event(90004, 10.0, cfg=CFG)
    full, late, none = (fly_conflict(e, a, CFG, grid=grid) for a in ("full", "detect", "none"))
    assert not full["breach"] and late["breach"] and none["breach"]
    assert late["events"] and late["events"][0]["start"] > full["events"][0]["start"] + 2.0
    assert len(full["events"]) == 1


def test_no_reflex_is_the_tactical_level_alone(grid):
    """The reflex that never engages changes nothing: same flight as with P forced to 0."""
    e = conflict_event(90003, 6.0, cfg=CFG)
    a = fly_conflict(e, "none", CFG, tactical="rule", duration=9.0, grid=grid)
    b = fly_conflict(e, "full", CFG, tactical="rule", duration=9.0, grid=grid, theta=0.999)
    assert not a["events"] and not [x for x in b["events"] if x["cause"] == "inferred"]


# ------------------------------------------------------------ the approach
def test_residuals_measure_the_wind():
    """In still air plus a cell, the two residuals are the cell's own wind."""
    fl = ApproachFlight(CFG, 20.0, 1000.0, 2000.0)
    worst = [0.0, 0.0]
    for k in range(5200):
        fl.step(None)
        if k > 300 and k % 50 == 0:
            tail, up = fl.residuals()
            worst = [max(worst[0], abs(tail[0] - fl.wind[0, 0])), max(worst[1], abs(up[0] + fl.wind[0, 2]))]
    assert fl.s[0] > 2300 and worst[0] < 0.6 and worst[1] < 0.6, worst


def test_shear_table_matches_a_flight():
    """An escape begun at an off-grid point, flown, against the look-up."""
    V = approach_speed(CFG)
    b = ShearBelief(CFG, V)
    table = ShearTable(b)
    i = int(np.flatnonzero((b.centre == 2500) & (b.strength == 20) & (b.radius == 1000))[0])
    for name, a in ((None, 0), ("shear_escape", 1)):
        fl, low = ApproachFlight(CFG, 20.0, 1000.0, 2500.0, start=-900.0), math.inf
        while fl.s[0] < 2500.0 - 900.0:
            fl.step(None)
        want = table.lowest(float(fl.s[0]))[a, i]
        while fl.s[0] < CFG.approach.length:
            fl.step(name)
            low = min(low, float(fl.ratio[0]))
        assert low == pytest.approx(want, abs=0.02), name


@pytest.mark.slow
def test_inferred_escape_from_shear():
    """The same for wind shear: the headwind is read before the airspeed falls."""
    r = {a: fly_approach(0, a, CFG, strength=20.0) for a in ("full", "detect", "none")}
    assert not r["full"]["lost"] and r["none"]["lost"] and r["detect"]["lost"]
    assert r["full"]["events"][0]["cause"] == "inferred" and len(r["full"]["events"]) == 1


def test_calm_approach_never_engages():
    r = fly_approach(1, "full", CFG, strength=0.0)
    assert not r["events"] and not r["lost"] and r["peak_p"] < 0.3
