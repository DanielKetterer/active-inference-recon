"""Timing of information rewards, isolation of the change and matched replays."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from demos.play_export import CFG, DEST
from mission.planner import G_of, Planner, TERMS
from mission.play_planner import PlayPlanner
from mission.guidance import MapCtx
from world.scenario import fixture


def test_last_sweep_and_return_still_have_mission_value():
    # Use a deliberately non-additive joint gain to catch double counting.
    terms = SimpleNamespace(plan_terms=lambda sw: (len(sw)**.5, .1*len(sw), .2*len(sw)))
    ctx = MapCtx(fixture('reacquire_gps').known())
    early = PlayPlanner(ctx, terms, information='before_last_sweep')
    old = PlayPlanner(ctx, terms)
    with pytest.raises(ValueError):
        Planner(ctx, terms, information='typo')

    def plan(kinds):
        state = SimpleNamespace(fuel=0, t=0)
        path = []
        for j, k in enumerate(kinds, 1):
            node = SimpleNamespace(parent=SimpleNamespace(state=state),
                                   state=SimpleNamespace(t=60*j, fuel=j),
                                   duration=60, ig_nav=j, threat=1, threat_ce=1,
                                   sweep=j if k=='S' else None, sweep_ce=j if k=='S' else None,
                                   terminal=k=='R', fuel_eval=.01, fuel_eval_ce=0.)
            path.append(node)
            state = node.state
        return path
    plans = [plan(k) for k in ('R', 'NR', 'SR', 'NSR', 'SSNR', 'SSNSR')]
    orig, changed = (p._score(plans) for p in (old, early))
    f = changed['full']
    np.testing.assert_allclose(f['ig_nav'], [0,0,0,1,1,6])
    np.testing.assert_allclose(f['ig_search'], [0,0,0,0,1,2**.5])
    assert f['u_detect'][2] > 0 and f['u_confirm'][2] > 0
    for mode in changed:
        for term in TERMS:
            if mode == 'full' and term in ('ig_nav', 'ig_search', 'c_timely'):
                continue
            np.testing.assert_array_equal(orig[mode][term], changed[mode][term])
    bonus = G_of(changed, 'goal_only') - G_of(changed, 'full')
    np.testing.assert_allclose(bonus[:4], [0,0,0,1], atol=1e-12)
    assert bonus[4] == pytest.approx(1 + 2**(-90/CFG.mission.timeliness_half_life))


def test_no_hidden_bonus_for_hypothetical_search():
    terms = SimpleNamespace(cell_value=lambda *args: (1., .1, .2))
    ctx = MapCtx(fixture('calibrate_edge').known())
    original = Planner(ctx, terms)._cell_values(np.eye(2))
    early = Planner(ctx, terms, information='before_last_sweep')._cell_values(np.eye(2))
    np.testing.assert_allclose(early['full'], original['full'] - 1.)
    np.testing.assert_array_equal(early['full'], early['goal_only'])
    np.testing.assert_array_equal(early['ce'], original['ce'])


def test_matched_policy_recordings():
    rows = json.loads((DEST/'information.json').read_text())
    assert len(rows) == 16
    fixtures = {r['scene']:r for r in rows if r['seed']==0}
    assert len(fixtures) == 4
    for row in rows:
        for mode in ('full','full_early'):
            r = row[mode]
            assert r['returned'] and r['fuel'] >= 6.5
            assert r['exposure'] == r['false'] == 0
            assert r['confirmed'] == [k for k,v in r['belief'].items() if v >= .95]
            if row['seed']==0:
                record = json.loads((DEST / f"{row['scene']}-{mode}.json").read_text())
                assert record['commands'][8:] == r['moves']
                assert r['fuel'] == pytest.approx(65-record['log'][-1]['truth'][-1])
    for row in fixtures.values():
        for d, move in zip(row['decisions'],row['full']['moves'][:-1], strict=True):
            assert d['sampled'] == move
            for m in ('full','full_early','goal'):
                assert sum(d[m]) == pytest.approx(1)
        # With one move left even a sweep has no later use for its observations.
        last = row['decisions'][-1]
        np.testing.assert_allclose(last['full_early'], last['goal'], atol=1e-12)
    d = fixtures['reacquire_gps']['decisions'][1]
    assert d['count'] == 460
    assert [np.argmax(d[k]) for k in ('goal', 'full', 'full_early')] == [1,9,4]
    for scene, counts in [('calibrate_edge',[4,0]), ('headwind_fuel',[0,3])]:
        repeats = [r for r in rows if r['scene']==scene and r['seed']]
        assert [r['seed'] for r in repeats] == list(range(1,7))
        assert [sum(len(r[m]['confirmed']) for r in repeats)
                for m in ('full','full_early')] == counts
