# active-inference-recon

A Reaper-class fixed-wing UAV agent that flies a reconnaissance mission
through GPS-denied zones. Every decision, from mission routing to sub-second
hazard response, comes from active inference, and a browser replay shows
why each one was made. This is the successor to the active-inference maze
project: Python computes, the page replays.

## Status

The spec is the definition of done. [HANDOFF.md](documentation/HANDOFF.md)
holds the acceptance checklist and the plan; read it first.

| Stage | State |
|---|---|
| R1: reading check | done; departures from the spec accepted (model sec. 11) |
| N1: aircraft and world | done |
| N2: navigation filter | done (two tests amended: rulings a, m) |
| N3: search map | done |
| N4: mission EFE | done; the "calibrate at the edge" orbit never occurred (recorded); landmark detour in 10/20 runs |
| N5: mission comparison | **partial**: H5.1 to H5.8 run; the spec's sweeps are pre-registered as H5.9 (ruling ak); sweep A's third run is under way (rulings al, am) |
| N6: viewer and page | **not done to spec**: an exploratory Flight lab exists; it will be pared to its visual layer and rebuilt on replay schema 1.0 |
| N6b: play mode | parked (not in the spec) |
| N7: 6-DOF dynamics | built on branch `n7-6dof`, all five spec tests pass; rulings av to ax await Daniel; merges after sweep A run 3's results are committed |
| N8: tactical level (IMM, intent, tactical EFE) | not started |
| N9: reflex level (hazard beliefs, precision arbitration) | not started |

N1 contains:

- `aircraft/guidance3dof.py`: the 3-DOF guidance model with limits, a stall
  margin and fuel flow from the drag polar.
- `world/wind.py`: steady wind plus Dryden turbulence (MIL-F-8785C),
  discretized exactly.
- `world/zones.py`, `world/scenario.py`: jammed and threat zones,
  landmarks, the seeded generator and four fixtures.
- `sensors/`: GPS, air data, heading, inertial, optical flow, landmark fix,
  search camera and traffic sensor.
- `demos/demo_n1.py`: a scripted flight through the `calibrate_edge`
  fixture. The pilot reads the true state, which is allowed only because
  there is no agent yet.

![N1 demo](documentation/figures/n1_demo.png)

N2 adds the navigation filter (`estimation/nav_ekf.py`), the free energy
module carried over from the maze, and the flight harness (`sim/flight.py`).

![N2 demo](documentation/figures/n2_demo.png)

N3 adds the search map (`estimation/search_map.py`): reports attributed
through the position belief, with exact footprint geometry
(`world/geometry.py`).

![N3 demo](documentation/figures/n3_demo.png)

N4 adds the mission agent. It replaces the test pilot: it is built from the
known map alone, fed sensor outputs alone, and flies every primitive on its
belief.

- `mission/guidance.py`: the 13 primitives, one guidance law each, shared by
  the planner and the executor. `mission/_path.c` is the planner's copy of
  the path loop in C, tested equal to the Python reference.
- `mission/rollout.py`: the covariance rollout, `nav_ekf` batched over plan
  nodes.
- `mission/search_terms.py`: joint search information over a plan's looks
  (exact enumeration, or quasi-Monte Carlo over 12 looks).
- `mission/planner.py`: the tree, every G term, selection, and the
  goal-only and certainty-equivalent baselines scored from the same
  evaluations.
- `mission/agent.py`, `sim/mission.py`: the agent and the mission runner.
- `experiments/n4_scenes.py`: the pre-registered scene protocol
  (`documentation/hypotheses.md`).

![N4 demo](documentation/figures/n4_demo.png)

N7 adds the 6-DOF model, run alongside N5 (it depends only on N1):

- `aircraft/dynamics6dof.py`: rigid body with quaternion attitude, batched
  over runs; drag on the 3-DOF polar, stall at C_L_max, first-order servos
  with position and rate limits, a saturation log (rulings an to ap).
- `aircraft/autopilot.py`: roll, sideslip, load-factor, altitude, pitch and
  airspeed loops, gains from the model's own transfer functions; the
  stall margin caps the load factor; `from_3dof` maps a 3-DOF command.
- `aircraft/maneuvers.py`: the six emergency maneuvers and their funnels
  (split-conformal, ruling aw); `experiments/n7_funnels.py` builds them
  offline.
- `world/gust3d.py`: body-axis u, v, w Dryden gusts.

![N7 demo](documentation/figures/n7_demo.png)

`documentation/milestone_notes.md` records what each milestone built, what
it left out, and what surprised me.

Not yet built, as stated limitations:

- the N1 to N3 demos still use the truth-reading test pilot; N4 onward uses
  the agent
- the value-to-go term (model sec. 11 v) is a receding-horizon heuristic,
  not expected free energy (accepted Dec 18 2026)
- the time cost (sec. 11 z) is a fuel shadow price plus a timeliness
  preference with a 2 h half-life; the half-life is a stated preference,
  not derived
- precision is gamma 64 with a habit prior (sec. 11 ab)
- the N5 sweeps (wind, GPS denial and flow dropout, sensor error) with 50
  seeds per cell and bootstrap intervals
- replay schema 1.0 and the scene page (N6)
- maneuver funnels on a speed and mass grid (N7 built cruise speed at two
  masses); angular gusts (sized and left out, model sec. 4.1)
- the tactical level: intruders with Markov intent, IMM tracking, tactical
  EFE, the encounter-cost link to the mission level (N8)
- the reflex level: hazard beliefs, wind-shear cells, precision
  arbitration, the emergency repertoire, the link from above (N9)
- fixtures for scenes 5 and 6

## Exploratory Flight lab (to be pared down)

`python -m demos.demo_n6` builds an offline page at `python/out/n6/index.html`
with the Flight lab, an Information cost view and Play mode. These were
built as exploration during N6 and are not the spec's N6: their recordings
come from a separate teaching planner (`mission/play_planner.py`), and they
include an agent the spec does not have (`full_early`). The plan in
[HANDOFF.md](documentation/HANDOFF.md) keeps the map and belief rendering
and retires the rest to the tag `n6-exploratory`.

## Run

On Windows, from a Miniconda prompt (see HANDOFF.md for details):

    conda create -n recon python=3.11 numpy scipy matplotlib pytest
    conda activate recon
    cd python
    set OMP_NUM_THREADS=1
    python -m pytest -q -m "not slow"   # fast tests, about 2 min

From `python/` on any platform:

    python -m pytest -q              # all but the scene protocol, about 9 min
    python -m pytest -q -m "not slow"   # skip the 50-seed runs and the N4 flights
    python -m pytest -q -m scene     # N4 scenes, about an hour on two cores
    python -m demos.demo_n1          # the N1 flight and figure
    python -m demos.demo_n2          # the filter, plus 50-seed consistency (about 30 s)
    python -m demos.demo_n3          # the same sweep with a tight and a wide belief
    python -m demos.demo_n4          # the agent flies calibrate_edge_noflow for an hour
    python -m experiments.n7_funnels # build the maneuver funnels (about 90 s)
    python -m demos.demo_n7          # the 6-DOF checks and funnels figure
    python ../tools/n7_mutants.py    # each N7 test catches a deliberate defect (about 1 min)
    python -m experiments.n4_scenes  # the pre-registered scene protocol
    python config.py                 # derived aircraft quantities and provenance counts
    python -m analysis.observability

NumPy, SciPy and Matplotlib only, plus gcc for one hot loop (the planner
falls back to Python without it). pymdp 0.0.7.1 (`--no-deps`) for the
outside check. No torch, no GPU.

## Data sources

Only public material is used:

- the U.S. Air Force MQ-9 fact sheets for mass, size, power and speeds
- the Beard and McLain Aerosonde nondimensional coefficients (values only)
- MIL-F-8785C for the Dryden turbulence
- NASA TM-100632 (Oseguera and Bowles) for the microburst model

No code, data or parameters from sponsored research are used. The aircraft
is Reaper-class in mass, size and speed, and generic in its aerodynamics.
