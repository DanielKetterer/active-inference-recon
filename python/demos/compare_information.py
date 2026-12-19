"""Paired policy experiments. No move overrides, including at handover.

Reproduce with OPENBLAS_NUM_THREADS=1 python -m demos.compare_information
after exporting Play. Only the experimental results file is written.
"""
import json
from multiprocessing import Pool

import numpy as np

from demos.play_decisions import APPROACH, inputs_after, outcome
from demos.play_export import DEST, FIXTURES, dump, run
from mission.planner import G_of, select
from mission.play_planner import PlayPlanner

PILOTS = ('full', 'full_early')
REPEATS = ('calibrate_edge', 'headwind_fuel')


def rescore(agent, rec):
    """Compare both rules on the very same tree before any further observations."""
    paths = agent.planner._last_paths
    alt = PlayPlanner(agent.ctx, agent.terms, agent.cfg, information='before_last_sweep')
    terms = alt._score(paths, rates=rec['rates'])
    gamma = agent.cfg.mission.gamma
    _, probs = select(rec['plans'], G_of(terms, 'full'), gamma, rec['lnE'])
    # Compare identical routes, including the prior and the delay on learning.
    routes = []
    for move in sorted({int(probs.argmax()), rec['picks']['full'], rec['action']}):
        ids = [j for j, p in enumerate(rec['plans']) if p[0] == move]
        for j in sorted({ids[int(np.argmin(G_of(t, 'full')[ids]))]
                         for t in (rec['terms'], terms)}):
            def score(t):
                f = t['full']
                return dict(nav=f['ig_nav'][j], camera=f['ig_search'][j],
                            total=-G_of(t, 'full')[j] + rec['lnE'][j]/gamma)
            routes.append(dict(plan=rec['plans'][j], full=score(rec['terms']),
                               full_early=score(terms)))
    return dict(count=len(paths), full=rec['marginals']['full'],
                full_early=probs, goal=rec['marginals']['goal_only'],
                sampled=rec['action'], routes=routes)


def pair(job):
    scene, seed = job
    def recorded(pilot):
        return json.loads((DEST / f'{scene}-{pilot}.json').read_text())

    baseline = recorded('full')
    tick = baseline['log'][APPROACH]['i']
    inputs = inputs_after(tick, seed)
    row = dict(scene=scene, seed=seed)
    for pilot in PILOTS:
        decisions = []

        def observe(agent, rec):
            if seed == 0 and pilot == 'full':
                decisions.append(rescore(agent, rec))

        flight = run((scene, pilot), decision=observe, inputs=inputs)
        assert flight['log'][APPROACH]['i'] == tick
        for key in ('truth', 'm', 'P'):
            np.testing.assert_allclose(flight['log'][APPROACH][key],
                                       baseline['log'][APPROACH][key], atol=1e-6, rtol=0)
        if seed == 0:
            assert flight['commands'] == recorded(pilot)['commands']
            if pilot == 'full':
                row['decisions'] = decisions
        row[pilot] = outcome(flight, 1)
    print(scene, seed, [(row[p]['confirmed'], row[p]['fuel']) for p in PILOTS], flush=True)
    return row


if __name__ == '__main__':
    jobs = [(s, 0) for s in FIXTURES]
    jobs += [(s, seed) for seed in range(1, 7) for s in REPEATS]
    with Pool(2) as pool:
        results = pool.map(pair, jobs, chunksize=1)
    dump(DEST/'information.json', results)
