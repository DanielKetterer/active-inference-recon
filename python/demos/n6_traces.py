"""Record small teaching examples from the simulator, including the experimental Full pilot."""
import json
from pathlib import Path

import numpy as np
from config import Config
from mission.guidance import NAMES
from mission.agent import MissionAgent
from mission.planner import TERMS
from mission.play_planner import PlayPlanner
from sim.mission import fly_mission
from world.scenario import fixture

TRACES = Path(__file__).resolve().parents[2] / 'web/traces'
EXAMPLES = {'denied_launch_3': 780, 'calibrate_edge': 1650}
MODES = ('full', 'full_early', 'goal_only', 'ce')


def decision(d, mode, gamma):
    """Marginal over first actions plus one representative plan for each."""
    options = []
    q, g = d['q'], d['G']
    logits = d['lnE'] - gamma * g
    for action, prob in enumerate(d['marginals'][mode]):
        ids = [i for i, plan in enumerate(d['plans']) if plan[0] == action]
        if not ids:
            continue
        i = max(ids, key=lambda j: logits[j])
        if action == d['action']:
            # Match the stored plan exactly, including ties between continuations.
            i = next(j for j in ids if tuple(d['plans'][j]) == tuple(d['plan']))
        options.append(dict(action=NAMES[action], p=float(prob), count=len(ids),
                            plan=[NAMES[a] for a in d['plans'][i]], q=float(q[i]),
                            prior=float(d['lnE'][i]), G=float(g[i]),
                            terms={k: float(d['terms'][mode][k][i]) for k in TERMS}))
    options.sort(key=lambda o: (-o['p'], o['G']-o['prior']/gamma))
    return dict(t=round(d['t'], 2), chosen=NAMES[d['action']], options=options)


def record(name, mode, seed=0):
    cfg = Config()
    sc = fixture(name, cfg)
    pilot = 'full' if mode == 'full_early' else mode
    rule = 'before_last_sweep' if mode == 'full_early' else 'all'
    agent = MissionAgent(sc.known(), cfg, mode=pilot, seed=seed, information=rule)
    agent.planner = PlayPlanner(agent.ctx, agent.terms, cfg, information=rule,
                                search_until=EXAMPLES[name])
    out = fly_mission(sc, mode=pilot, seed=seed, cfg=cfg, decide='sample', agent=agent,
                      max_time=EXAMPLES[name])
    # Use the default log cadence. Remove the possible extra tick from float drift.
    n = min(len(out['t']), EXAMPLES[name]+1)
    def series(a, digits=2):
        return np.asarray(a[:n]).round(digits).tolist()
    cov = out['P'][:, :2, :2]
    frames = dict(t=series(out['t'], 1), x=series(out['x']), y=series(out['y']),
                  heading=series(out['psi'], 5), mx=series(out['m'][:, 0]),
                  my=series(out['m'][:, 1]), xx=series(cov[:, 0, 0], 5),
                  xy=series(cov[:, 0, 1], 5), yy=series(cov[:, 1, 1], 5),
                  gps=out['gps_up'][:n].tolist(), wind=series(out['wind_hat']),
                  fuel=series(out['fuel']))
    looks = [dict(t=round(v['t'], 2), report=bool(v['detect']),
                  cells=[[int(i) for i in c['cell']] + [round(c['post'], 6)]
                         for c in v['cells']]) for v in out['looks']]
    decisions = [decision(d, pilot, cfg.mission.gamma) for d in out['decisions']
                 if round(d['t'], 2) <= frames['t'][-1]]
    return dict(fixture=name, seed=seed, mode=mode, gamma=cfg.mission.gamma,
                zone=sc.known()['jammed'][0].tolist(), cell=sc.cell, base=sc.base.tolist(),
                prior=sc.intel_prior.tolist(), frames=frames, looks=looks, decisions=decisions)


def main():
    TRACES.mkdir(exist_ok=True)
    for name in EXAMPLES:
        for mode in MODES:
            trace = record(name, mode)
            path = TRACES / f'{name}_{mode}.json'
            path.write_text(json.dumps(trace, separators=(',', ':'), allow_nan=False)+'\n')
            print(path.name, len(trace['frames']['t']), len(trace['looks']),
                  len(trace['decisions']), flush=True)


if __name__ == '__main__':
    main()
