"""The two worked examples in the offline Information cost lesson."""
import json

import numpy as np
import pytest

from demos.play_decisions import DEST, NE, ORBIT, SWEEP, WEST, inputs_after


def test_noise_pairs_preserve_the_fork():
    original = inputs_after(3331, 0)
    fresh = inputs_after(3331, 1)
    np.testing.assert_array_equal(original[:3332], fresh[:3332])
    np.testing.assert_array_equal(original[:, :2], fresh[:, :2])
    assert not np.array_equal(original[3332:, 2:], fresh[3332:, 2:])
    np.testing.assert_array_equal(inputs_after(3331, 1), fresh)


def test_forecasts_and_sampling():
    cases = json.loads((DEST/'decisions.json').read_text())
    early, late = cases['2'], cases['11']
    assert early['count'] == 460 and late['count'] == 24
    for case in (early, late):
        p = np.asarray(case['weights'])
        assert p.shape == (101, 13) and np.min(p) >= 0
        np.testing.assert_allclose(p.sum(1), 1, atol=1e-9, rtol=0)
        for r in case['routes']:
            assert r['moves'][0] == r['result']['moves'][0] == r['move']
            for trip in (r, r['result']):
                assert trip['moves'][-1] == 12
                assert len(trip['moves']) == case['left']+1
                assert len(trip['sweeps']) == trip['moves'].count(SWEEP)
                assert trip['fuel'] >= 6.5
    a, b, west = early['routes']
    assert early['sample'] == WEST == west['move']
    assert np.argmax(early['weights'], axis=1).tolist() == [NE]*29 + [ORBIT]*72
    assert np.argmax(early['navOnly']) == WEST
    assert np.argmax(early['searchOnly']) == ORBIT
    assert a['mission'] + a['habit'] - b['mission'] == pytest.approx(.05717, abs=1e-5)
    assert b['reward'] - a['reward'] == pytest.approx(.20227, abs=1e-5)
    assert a['fuel'] > b['fuel'] and a['result']['fuel'] < b['result']['fuel']
    assert all(r['result']['confirmed'] == ['J13'] for r in early['routes'])
    assert np.all(np.argmax(late['weights'], axis=1) == SWEEP)
    sweep, orbit = late['routes']
    assert sweep['result']['sweeps'] == ['J13', 'J14']
    assert orbit['sweeps'] == ['J13'] and orbit['result']['sweeps'] == []
    assert orbit['result']['first']['cell'] == 'K13'


def test_matched_repeats():
    pairs = json.loads((DEST/'sensitivity.json').read_text())
    assert [p['seed'] for p in pairs] == list(range(1, 13))
    diffs = []
    for p in pairs:
        for key, move in [('ne', NE), ('orbit', ORBIT)]:
            r = p[key]
            assert r['moves'][0] == move and r['returned'] and r['fuel'] >= 6.5
            assert r['exposure'] == r['false'] == 0
            assert r['confirmed'] == [k for k,v in r['belief'].items() if v >= .95]
        assert p['orbit']['fuel'] > p['ne']['fuel']
        diffs.append(len(p['orbit']['confirmed']) - len(p['ne']['confirmed']))
    assert [diffs.count(d) for d in (-1, 0, 1)] == [2, 9, 1]
