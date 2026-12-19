"""N6b matched fixtures. Offline export only. No changes to mission defaults."""
import base64
from dataclasses import asdict
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import numpy as np

from config import Config, G0
from aircraft.guidance3dof import Guidance3DOF, State3
from estimation.nav_ekf import NavParams
from estimation.search_map import gauss_hermite_2d
from mission.agent import MissionAgent
from mission.play_planner import PlayPlanner
from mission.planner import chosen_plan
from mission.guidance import Primitive, NAMES
from sensors import Truth
from sensors.air_data import AirData
from sensors.heading import Heading
from sensors.gps import GPS
from sensors.camera import Camera
from sensors.landmark import LandmarkFix
from sensors.optical_flow import OpticalFlow
from world.scenario import fixture, FIXTURES
from world.wind import DrydenTurbulence

DEST = Path(__file__).resolve().parents[2] / 'web/play-data'
CFG = Config()
SEED, TURNS, BUDGET = 0, 12, 65.0
# The same sensor gets the same draw at the same tick regardless of prior dropouts.
def tape():
    rng = np.random.default_rng(SEED)
    a = rng.normal(size=(32000, 14))
    a[:, :2] = DrydenTurbulence(CFG, rng=np.random.default_rng(SEED+10000)).series(len(a))
    a[:, 12:] = rng.random((len(a), 2))
    return a.astype('<f4')


class Noise:
    def __init__(self, offset, uniform=None):
        self.offset, self.uniform = offset, uniform

    def normal(self, loc, scale, size=None):
        start = self.offset
        self.offset += size or 1
        return loc + scale * (self.row[start:self.offset] if size else self.row[start])

    def random(self):
        return self.row[self.uniform]


def dump(path, obj):
    path.write_text(json.dumps(obj, separators=(',', ':'), allow_nan=False,
                               default=lambda x: x.tolist()) + '\n')


def settings(a):
    g = Guidance3DOF(CFG)
    nodes, w = gauss_hermite_2d([0, 0], np.eye(2), CFG.search.gh_nodes)
    scenes = {}
    for name in FIXTURES:
        sc = fixture(name)
        scenes[name] = dict(sc.known(), fuel_budget=BUDGET, targets=sc.target_positions,
                            steady=sc.wind_steady, bias=sc.heading_bias, scale=sc.airspeed_scale)
    dump(DEST/'world.json', dict(scenes=scenes, turns=TURNS, seed=SEED,
         inputs=base64.b64encode(a.tobytes()).decode(), names=NAMES,
         nav=asdict(NavParams.from_config()), config=asdict(CFG),
         gh=np.column_stack((nodes, w)), gravity=G0,
         plane={k:v for k,v in vars(g).items() if k!='cfg'}))


def run(job, *, replay_prefix=None, decision=None, inputs=None):
    """Export a game, or reconstruct the belief after a sequence of player moves.

    A prefix starts after the common approach. It bypasses policy sampling,
    so this reconstructs the sensor and filter state, not the habit prior.

    An optional decision callback can inspect or override one sampled move
    after the normal draw. Return the flight instead of replacing a fixture.
    """
    name, mode = job
    if inputs is not None and decision is None:
        raise ValueError("Experimental inputs require a decision callback")
    a = (tape() if inputs is None else inputs).astype(float)
    sc = fixture(name)
    sc.fuel_budget = BUDGET
    pilot = 'full' if mode in ('script', 'full_early') else mode
    agent = MissionAgent(sc.known(), CFG, mode=pilot, decide='sample', seed=SEED)
    rule = 'before_last_sweep' if mode == 'full_early' else 'all'
    agent.planner = PlayPlanner(agent.ctx, agent.terms, CFG, information=rule)
    g = Guidance3DOF(CFG)
    speed = CFG.airframe.v_cruise / (1+sc.airspeed_scale)
    s = State3(*sc.base, speed, math.pi/2, 0)
    noise = Noise(2)
    air, hdg = AirData(CFG, sc.airspeed_scale, noise), Heading(CFG, sc.heading_bias, noise)
    gps = GPS(CFG, sc.zones, noise)
    flow = OpticalFlow(CFG, noise)
    lm = LandmarkFix(CFG, sc.zones, noise)
    cam = Camera(CFG, sc.target_positions, noise)
    cam_on, prim, exposure, log, commands = False, None, 0, [], []
    covered = genuine = 0
    for i,row in enumerate(a):
        t = i/10
        c, sn = math.cos(s.psi), math.sin(s.psi)
        wind = sc.wind_steady + [c*row[0]-sn*row[1], sn*row[0]+c*row[1]]
        tr = Truth(t=t, x=s.x, y=s.y, V=s.V, psi=s.psi, phi=s.phi,
                   ground_velocity=np.array([c*s.V, sn*s.V])+wind)
        noise.row, noise.offset = row, 2
        obs = dict(air=air.read(tr), heading=hdg.read(tr), fuel=s.fuel_burned,
                   gps=gps.read(tr) if i%10==0 else None)
        noise.offset, noise.uniform = 8, 12
        obs['flow'] = flow.read(tr)
        noise.offset, noise.uniform = 10, 13
        obs['landmark'] = lm.read(tr)
        obs['camera'] = cam.read(tr, sweeping=cam_on)
        if decision is not None and obs['camera'] and cam.target_in_footprint(tr):
            covered += 1
            genuine += int(obs['camera']['detect'])
        agent.observe(t, obs)
        if prim:
            bank, cam_on, finished = prim.command(*agent.view())
        empty = s.fuel_burned >= BUDGET
        if not prim or finished or t-start > CFG.mission.primitive_timeout or empty:
            agent.ekf.predict_to(t)
            e = agent.ekf
            cells = agent.smap.cell_probs().ravel()
            log.append(dict(i=i, truth=s.as_array(), m=e.m, P=e.P.flatten(),
                            cells={j:v for j,v in enumerate(cells)
                                   if abs(v-sc.intel_prior.flat[j])>1e-10},
                            looks=len(agent.looks), exposure=exposure))
            if empty or (prim and prim.terminal):
                break
            if mode=='script':
                # Additional golden exercise covers Orbit, which no agent selected.
                action = ([2]*8+[9,11,2,3,4,5,6,7,8,10,12])[len(commands)]
                prim = Primitive(action, agent.ctx, *agent.view())
                assert prim.feasible
            elif replay_prefix is not None and len(commands) >= 8:
                turn = len(commands) - 8
                if turn == len(replay_prefix):
                    return agent
                action = replay_prefix[turn]
                prim = Primitive(action, agent.ctx, *agent.view())
                if not prim.feasible or prim.terminal:
                    raise ValueError("Expected a feasible nonterminal move")
            elif len(commands)<8 or len(commands)>=8+TURNS:
                action = 2 if len(commands)<8 else 12
                prim = Primitive(action, agent.ctx, *agent.view())
            else:
                rec = agent.plan(moves_left=TURNS - (len(commands) - 8))
                action, prim = rec['action'], agent.prim
                if decision is not None:
                    forced = decision(agent, rec)
                    if forced is not None and forced != action:
                        if not any(p[0] == forced for p in rec['plans']):
                            raise ValueError("Move has no feasible plan")
                        plan = chosen_plan(rec['plans'], rec['q'], forced)
                        rec.update(sampled=action, action=forced, plan=plan)
                        agent.tail = plan[1:]
                        action = forced
                        prim = agent.prim = Primitive(action, agent.ctx, *agent.view())
            start = t
            commands.append(action)
            bank, cam_on, _ = prim.command(*agent.view())
        exposure += int(sc.zones.in_threat(s.x,s.y))
        agent.phi_est += (1-math.exp(-.1/CFG.limits.tau_phi))*(bank-agent.phi_est)
        s, _ = g.step(s,bank,speed,wind,.1)
    else:
        raise RuntimeError("Noise tape ran out")
    if replay_prefix is not None:
        raise ValueError("Mission ended before the requested decision")
    record = dict(name=name, mode=mode, commands=commands, log=log)
    if decision is not None:
        record.update(covered=covered, genuine=genuine, returned=bool(finished and not empty))
        return record
    dump(DEST/f'{name}-{mode}.json',record)
    print(name,mode,t,commands,flush=True)


if __name__ == '__main__':
    DEST.mkdir(exist_ok=True)
    settings(tape())
    jobs = [(name, mode) for mode in ('full','full_early','goal_only','ce') for name in FIXTURES]
    jobs.append(('calibrate_edge','script'))
    if '--resume' in sys.argv:
        jobs = [job for job in jobs if not (DEST/('%s-%s.json'%job)).exists()]
    with Pool(2) as pool:
        pool.map(run,jobs,chunksize=1)
