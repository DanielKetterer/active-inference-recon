"""Matched first moves from Full's recorded Search in the dark flight.

Run with OPENBLAS_NUM_THREADS=1 python -m demos.play_decisions.
Only writes decisions.json and sensitivity.json. The historical flights stay untouched.
"""
import json
from multiprocessing import Pool

import numpy as np

from demos.play_export import BUDGET, CFG, DEST, TURNS, dump, run, tape
from estimation.nav_ekf import wind_world
from mission.guidance import ORBIT, SWEEP
from mission.planner import G_of, select
from world.scenario import fixture

SCENE = 'reacquire_gps'
NE, WEST = 1, 4
CASES = {2: (NE, ORBIT, WEST), 11: (SWEEP, ORBIT)}
APPROACH = 8


def label(cell):
    x, y = cell
    return chr(65 + int(x)) + str(int(y) + 1)


def inputs_after(tick, seed):
    """Resample only future sensor noise. Preserve body gusts and the decision tick."""
    a = tape()
    if seed:
        rng = np.random.default_rng(seed)
        future = a[tick + 1:]
        future[:, 2:12] = rng.normal(size=(len(future), 10))
        future[:, 12:] = rng.random((len(future), 2))
    return a


def outcome(record, turn):
    # Truth enters only after the flight ends.
    sc = fixture(record["name"])
    log, moves = record['log'], record['commands']
    start = APPROACH + turn - 1
    end = log[-1]
    actual = set(sc.targets)
    probs = sc.intel_prior.copy()
    for j, value in end['cells'].items():
        probs.flat[j] = value
    yes = {(int(x), int(y)) for y, x in np.argwhere(probs >= CFG.mission.confirm_threshold)}
    return dict(moves=moves[start:], seconds=(end['i'] - log[start]['i']) / 10,
                fuel=BUDGET - end['truth'][-1], returned=record['returned'],
                exposure=end['exposure']/10, covered=record['covered'], genuine=record['genuine'],
                confirmed=sorted(map(label, yes & actual)), false=len(yes - actual),
                belief={label((x, y)): probs[y, x] for x, y in sorted(actual)},
                sweeps=[label(sc.cell_of(*log[j]['m'][:2])) for j in range(start, len(moves))
                        if moves[j] == SWEEP])


def first_step(record, turn):
    j = APPROACH + turn - 1
    start, finish = record['log'][j:j+2]
    _, cov = wind_world(finish['m'], finish['P'].reshape(8, 8))
    return dict(windSpread=np.sqrt(np.trace(cov)/2),
                fuel=finish['truth'][-1] - start['truth'][-1],
                seconds=(finish['i']-start['i'])/10,
                cell=label(fixture(SCENE).cell_of(*finish['m'][:2])))


def branch(job):
    turn, move, seed = job
    reference = json.loads((DEST / f'{SCENE}-full.json').read_text())
    index = APPROACH + turn - 1
    expected = reference['log'][index]

    def force(agent, rec):
        if len(agent.decisions) == turn:
            assert rec['tail_prev'] == agent.decisions[turn - 2]['plan'][1:]
            assert rec['action'] == reference['commands'][index]
            return move

    record = run((SCENE, 'full'), decision=force, inputs=inputs_after(expected['i'], seed))
    assert record['commands'][:index+1] == reference['commands'][:index] + [move]
    state = record['log'][index]
    assert state['i'] == expected['i']
    for key in ('truth', 'm', 'P'):
        np.testing.assert_allclose(state[key], expected[key], atol=1e-6, rtol=0)
    assert record['returned']
    result = outcome(record, turn)
    if not seed:
        result['first'] = first_step(record, turn)
    print(job, result['confirmed'], result['fuel'], flush=True)
    return result


def sensitivity():
    # Twelve paired repeats, fixed layout and policy draws, different future readings.
    with Pool(2) as pool:
        trials = pool.map(branch, [(2, move, seed) for seed in range(1, 13)
                                   for move in (NE, ORBIT)], chunksize=1)
    return [dict(seed=i//2 + 1, ne=trials[i], orbit=trials[i+1])
            for i in range(0, len(trials), 2)]


def forecast(agent, rec, turn):
    """Read only the common plan tree, prior and scores available at this decision."""
    plans, terms = rec['plans'], rec['terms']
    goal, full = (G_of(terms, mode) for mode in ('goal_only', 'full'))
    gamma = agent.cfg.mission.gamma
    reward = goal - full  # includes the search information's delay discount
    nav = terms['full']['ig_nav']

    def probabilities(bonus):
        return select(plans, goal - bonus, gamma, rec['lnE'])[1]

    weights = [probabilities(reward * (i/100)) for i in range(101)]
    routes = []
    for move in CASES[turn]:
        ids = [i for i, plan in enumerate(plans) if plan[0] == move]
        # Compare the same representative routes across the entire slider.
        # For these cases each is highest weight within its move at both ends.
        i = min(ids, key=lambda j: full[j])
        assert goal[i] <= min(goal[ids]) + 1e-10
        path = agent.planner._last_paths[i]
        routes.append(dict(move=move, moves=plans[i],
            sweeps=[label(n.sweep[0]) for n in path if n.sweep is not None],
            seconds=path[-1].state.t-agent.t, fuel=BUDGET-path[-1].state.fuel,
            firstFuel=path[0].state.fuel-agent.fuel, firstSeconds=path[0].duration,
            mission=-goal[i], habit=rec['lnE'][i]/gamma, nav=nav[i],
            search=terms['full']['ig_search'][i], reward=reward[i]))
    return dict(turn=turn, left=TURNS-turn+1, count=len(plans),
                cell=label(agent.ctx.cell_of(*agent.view()[:2])), fuel=BUDGET-agent.fuel,
                sample=rec['action'], weights=np.round(weights, 10),
                navOnly=probabilities(nav), searchOnly=probabilities(reward-nav), routes=routes)


def examples():
    cases = {}

    def inspect(agent, rec):
        turn = len(agent.decisions)
        if turn in CASES:
            cases[turn] = forecast(agent, rec, turn)

    flight = run((SCENE, 'full'), decision=inspect)
    reference = json.loads((DEST / f'{SCENE}-full.json').read_text())
    assert flight['commands'] == reference['commands']
    for turn, case in cases.items():
        for route in case['routes']:
            move = route['move']
            if move == case['sample']:
                route['result'] = outcome(flight, turn)
                route['result']['first'] = first_step(flight, turn)
            else:
                route['result'] = branch((turn, move, 0))
    return cases


if __name__ == '__main__':
    dump(DEST/'decisions.json', examples())
    dump(DEST/'sensitivity.json', sensitivity())
