"""N8 batch 3: the upward link (proposed cg). The pass rules are in
hypotheses.md, "N8. Consistency test of the upward link"."""

import math

import numpy as np
import pytest

from config import Config
from sim.mission import fly_mission
from sim.traffic import MissionTraffic
from tactical.link import TrafficBelief
from tactical.planner import CLIMB, CONTINUE, PathReference, Reference, TacticalPlanner, command, drag_fuel
from aircraft.guidance_height import HeightState
from estimation.traffic_imm import TrafficIMM
from world.scenario import generate
from world.traffic import Intruder, TrafficField, STRAIGHT

SEED = 1001


def quiet(cfg):
    cfg.encounters.rate_busy = cfg.encounters.rate_quiet = 0.0
    return cfg


class Planted(TrafficField):
    """No random arrivals: head-on intruders at set times."""

    def __init__(self, seed, area, cfg, times):
        super().__init__(seed, area, quiet(cfg))
        self.times = list(times)

    def step(self, dt, t, x, y, psi, h):
        super().step(dt, t, x, y, psi, h)
        if self.times and t >= self.times[0]:
            self.times.pop(0)
            a = Intruder((x + 7000 * math.cos(psi), y + 7000 * math.sin(psi), h), psi + math.pi,
                         90.0, h, np.random.default_rng(self.count), self.cfg, STRAIGHT)
            a.left = 1e9
            self.live[self.count] = a
            self.count += 1


def _fly(times, link=True, T=1500.0, cfg=None):
    cfg = cfg or Config()
    sc = generate(SEED, cfg)
    tr = MissionTraffic(sc, cfg, SEED, link=link, field=Planted(SEED, sc.area, cfg, times))
    return tr, fly_mission(sc, "full", SEED, cfg, traffic=tr, max_time=T)


@pytest.fixture(scope="module")
def flown():
    return _fly([300.0, 800.0])


# --------------------------------------------------------- the pass rules
def test_the_report_matches_the_flight(flown):
    """Each engagement's cost, recomputed from the true states."""
    tr, _ = flown
    cfg, tc, g = tr.cfg, tr.cfg.tactical, tr.g
    assert len(tr.level.log) >= 2 and max(e["cost"] for e in tr.level.log) > 0.3
    for k, e in enumerate(tr.level.log):
        rows = [r for r in tr.flown if r[0] == k]
        dev = work = 0.0
        for _, s, n, ref in rows:
            # distance to the path as a chain of straight pieces, extended at its end
            a, b = ref.xy[:-1], ref.xy[1:].copy()
            b[-1] = a[-1] + (b[-1] - a[-1]) * 1000.0
            p, d = np.array([s.x, s.y]), b - a
            u = np.clip(((p - a) * d).sum(1) / (d ** 2).sum(1), 0, 1)
            off = np.hypot(*(p - a - u[:, None] * d).T).min()
            dev += 0.1 / 30.0 * ((off / tc.path_allowance) ** 2
                                 + ((s.h - cfg.atmosphere.altitude) / tc.height_allowance) ** 2)
            work += 0.1 * (drag_fuel(g, s, n) - g.fuel_flow(ref.V, 0.0, g.mass(s)))
        dev /= e["allowance"] ** 2
        ref, s0, s1 = rows[-1][3], rows[0][1], rows[-1][1]
        behind = float(ref.ahead(ref.offsets(s0.x, s0.y)[0], 0.1 * len(rows)) - ref.offsets(s1.x, s1.y)[0])
        speed = np.hypot(*(ref.xy[1] - ref.xy[0])) / ref.dt
        fuel = e["fuel_price"] * max(work + behind / speed * g.fuel_flow(ref.V, 0.0, g.mass(s1)), 0.0)
        true, said = dev + fuel, e["deviation"] + e["fuel"]
        assert abs(true - said) <= max(0.1 * true, 0.1), (k, true, said)


def test_the_charge_matches_the_bill():
    """Rates, dodges and losses drawn from the prior, regions crossed over and
    over: what is charged on the way in averages what is then paid."""
    cfg, rng, gap = Config(), np.random.default_rng(0), []
    tc = cfg.tactical
    price = 0.6 * (50.0 + tc.encounter_stake)
    w = tc.encounter_prior_loss_n
    for _ in range(4000):
        b, x, y = TrafficBelief(60000.0, cfg), 10000.0, 50000.0
        lam = rng.gamma(cfg.tactical.encounter_prior_a) / cfg.tactical.encounter_prior_b
        r = int(b.region(x, y))
        p = rng.beta(tc.encounter_prior_loss * w, (1 - tc.encounter_prior_loss) * w)
        for _ in range(6):
            charge = b.charge_rate()[r] * 900.0
            n = rng.poisson(lam * 900.0)
            lost = rng.binomial(n, p)
            gap.append(charge - n * tc.encounter_prior_cost - lost * price)
            b.flew(x, y, 900.0)
            for k in range(n):
                b.met(x, y)
                b.paid(tc.encounter_prior_cost, float(k < lost), tc.encounter_stake)
    g = np.array(gap).reshape(4000, 6).mean(1)
    assert abs(g.mean()) < 3 * g.std() / math.sqrt(len(g))


def test_the_cut_arm_learns_nothing(flown):
    tr, _ = _fly([300.0], link=False, T=600.0)
    prior = TrafficBelief(60000.0, tr.cfg)
    assert tr.level.met >= 1 and tr.level.log                       # it did meet traffic
    b = tr.level.belief
    assert np.array_equal(b.a, prior.a) and np.array_equal(b.b, prior.b) and b.cost == prior.cost
    learned = flown[0].level.belief
    assert learned.a.sum() == prior.a.sum() + 2 and learned.n_met == 3.0
    assert learned.b.sum() - prior.b.sum() == pytest.approx(1500.0, abs=1.0)


def test_no_traffic_and_nothing_charged_changes_nothing():
    cfg = quiet(Config())
    cfg.tactical.encounter_prior_cost = cfg.tactical.encounter_prior_loss = 0.0
    sc = generate(SEED, cfg)
    a = fly_mission(sc, "full", SEED, cfg, max_time=600.0)
    b = fly_mission(sc, "full", SEED, cfg, max_time=600.0, traffic=MissionTraffic(sc, cfg, SEED))
    for k in ("x", "y", "psi", "fuel"):
        assert np.array_equal(a[k], b[k]), k
    assert [d["plan"] for d in a["decisions"]] == [d["plan"] for d in b["decisions"]]


# --------------------------------------------------------- the pieces
def test_a_plan_is_charged_for_the_regions_it_crosses(flown):
    tr, r = flown
    pl, b = r["agent"].planner, tr.level.belief
    ag = r["agent"]
    x, y, psi = ag.view()
    out = pl.evaluate(ag.ekf.m, ag.ekf.P, x, y, psi, 0.0, ag.fuel, ag.t)
    rate = b.charge_rate()
    for i in range(0, len(out["plans"]), 97):
        by_hand = sum(row[0] * rate[min(int(row[7] // 20000), 2) * 3 + min(int(row[6] // 20000), 2)]
                      for n in out["paths"][i] for row in n.path.blocks if 0 <= row[6] < 60000 and 0 <= row[7] < 60000)
        for k in ("full", "goal_only", "ce"):
            assert out["terms"][k]["c_encounter"][i] == pytest.approx(by_hand, rel=0.02, abs=1e-6)


def test_learning_raises_the_charge_where_traffic_was_met():
    b = TrafficBelief(60000.0, Config())
    before = b.charge_rate().copy()
    b.flew(30000.0, 30000.0, 900.0)
    b.flew(50000.0, 50000.0, 900.0)
    for _ in range(3):
        b.met(30000.0, 30000.0)
        b.paid(1.0, 0.15, 8.0)
    after = b.charge_rate()
    each = 1.0 + (1.0 + 0.45) / 23.0 * 0.6 * 58.0
    assert after[4] == pytest.approx(4.0 / 4500.0 * each) and after[8] < after[0]
    assert b.a[0] / b.b[0] == 1.0 / 3600.0                  # its rate is untouched; a cost is learned for all


def test_an_intruder_lost_and_found_is_one_encounter(flown):
    assert flown[0].level.met == 2


def test_the_dodge_is_flown_and_the_path_rejoined(flown):
    tr, r = flown
    assert not tr.met_lost and tr.refused == 0
    e = np.array([v[4] for v in tr.track])
    assert 0.02 < e.mean() < 0.5 and not e[-1]
    assert abs(tr.track[-1][3] - tr.cfg.atmosphere.altitude) < 1.0


def test_allowance_tightens_as_fuel_runs_out(flown):
    lv = flown[0].level
    ag, fuel = lv.mission, lv.mission.fuel
    got = []
    for share in (0.2, 0.8, 0.9, 0.99):
        ag.fuel = share * ag.ctx.budget
        got.append(lv.allowance())
    ag.fuel = fuel
    assert got[0] == 1.0 and got[-1] == lv.cfg.tactical.allowance_floor
    assert all(a >= b for a, b in zip(got, got[1:])) and got[2] < 1.0


def test_a_straight_path_reference_is_the_reference():
    cfg = Config()
    V, h = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    a, t = Reference(100.0, -50.0, 0.6, h, V), np.arange(0, 60.5, 0.5)
    b = PathReference(np.stack([100 + V * t * math.cos(0.6), -50 + V * t * math.sin(0.6)], 1),
                      np.full(len(t), 0.6), h, V, 0.5)
    rng = np.random.default_rng(0)
    for x, y in rng.uniform(0, 5000, (20, 2)):
        assert b.offsets(x, y) == pytest.approx(a.offsets(x, y), abs=1e-6)
        assert b.guide(x, y) == pytest.approx(a.guide(x, y), abs=1e-6)
    along = a.offsets(2000.0, 1500.0)[0]
    assert b.ahead(along, 30.0) == pytest.approx(a.ahead(along, 30.0), abs=1e-6)
    assert b.ahead(along, 90.0) == pytest.approx(a.ahead(along, 90.0), abs=1e-6)   # past its end


def test_wind_reaches_the_plan():
    """20 m/s from the side moves a 30 s plan by 600 m, and the risk with it."""
    cfg = Config()
    V, h = cfg.airframe.v_cruise, cfg.atmosphere.altitude
    p, s = TacticalPlanner(cfg), HeightState(0.0, 0.0, V, 0.0, 0.0, h=h)
    f = TrafficIMM(np.array([500.0, 2300.0, h]), np.eye(3) * 100.0, cfg=cfg)
    f.m[:, 3], f.P[:, 3:, 3:], f.mu = V, np.eye(3), np.array([0.97, 0.01, 0.01, 0.01])
    t = np.arange(0, 60.5, 0.5)
    ref = PathReference(np.stack([V * t, 20.0 * t], 1), np.zeros(len(t)), h, V, 0.5)
    still = p.evaluate(s, Reference(0, 0, 0, h, V), [f], "no_info")
    blown = p.evaluate(s, ref, [f], "no_info", wind=(0.0, 20.0))
    end = blown["tree"].track[-1][blown["tree"].node[-1][0], -1]
    assert end[1] == pytest.approx(600.0, abs=60.0)
    assert blown["terms"]["deviation"][0] < 0.01
    assert blown["p_loss"][0] > still["p_loss"][0] + 0.05


def test_one_loss_does_not_make_the_whole_map_worthless():
    """Pilot mission 1010: a loss at the first encounter raised the expected
    cost of every later one to 12.6 nats, and the aircraft went home."""
    b = TrafficBelief(60000.0, Config())
    before = b.cost
    b.met(10000.0, 50000.0)
    b.paid(0.2, 1.0, 8.0)
    assert before < b.cost < 2.0 * before
    for _ in range(5):                                  # but losses that keep coming do count
        b.met(10000.0, 50000.0)
        b.paid(0.2, 1.0, 8.0)
    assert b.cost > 3.0 * before
