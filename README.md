# active-inference-recon

A Reaper-class fixed-wing UAV agent that flies a reconnaissance mission
through GPS-denied zones. Every decision, from mission routing to sub-second
hazard response, comes from active inference, and a browser replay shows
why each one was made. Release 1 is live at
[danielketterer.github.io/recon](https://danielketterer.github.io/recon/). This is the successor to the active-inference maze
project: Python computes, the page replays.

## Status

The spec is the definition of done. [HANDOFF.md](documentation/HANDOFF.md)
holds the acceptance checklist and the plan; read it first. N1 to N7 are
done and N8 starts next, from its "Start here" section.

| Stage | State |
|---|---|
| R1: reading check | done; departures from the spec accepted (model sec. 11) |
| N1: aircraft and world | done |
| N2: navigation filter | done (two tests amended: rulings a, m) |
| N3: search map | done |
| N4: mission EFE | done; the "calibrate at the edge" orbit never occurred (recorded); landmark detour in 10/20 runs then, 4/20 on the current planner (a near-tie that ruling al's revision moved, `hypotheses.md`) |
| N5: mission comparison | done: the spec's sweeps (H5.9, 2,400 missions) scored. The planners beat the lawnmower in every cell and almost never failed; the information terms and the covariance in the risk terms did not measurably help; CE did not fail more in wind, so the spec's directional N5 test is not met (recorded) |
| N6: viewer and page | done, released Dec 21: four replayed scenes and N5's results, every number traced to its file; rulings ay to bd |
| N7: 6-DOF dynamics | done (PR #2): all five spec tests pass; rulings an to ax |
| N8: tactical level (IMM, intent, tactical EFE) | under way on `n8-tactical`: rulings be to bm made (one hazard price for all levels, 3-DOF flight with height, 200 m climb step, elevation from the traffic sensor); the shared cost table, 3-DOF height model, simulated traffic, its tracker, the tactical planner, its three baselines and the link to the mission level are built; scored Dec 23 (1,400 runs): far fewer losses of separation than a fixed rule, unresolved against an agent that trusts its best guess, nothing gained from the information term or the upward link, so two of the five spec tests are not passed (recorded). The missions exposed a fuel defect in the mission planner, and testing its repair a steering one; both fixed since (rulings cn, co) |
| N9: reflex level (hazard beliefs, precision arbitration) | scored Dec 25 (1,360 events): acting on an inferred hazard keeps the speed margin in wind shear (lost in 18 of 100 downbursts, against 90 when waiting for a measurement), but against late traffic it adds less than the margin set in advance, so the spec's onset test is not passed (recorded). On the page as scene 6 and its results section |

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

N6 adds the replay and its page:

- `interface/replay.py`: replay schema 1.0, one stream per level on one
  clock, and a recorder that only reads.
- `experiments/n6_scenes.py`: four scenes registered in
  `documentation/hypotheses.md` before they were flown, each with a
  checkable condition for the frame its button lands on.
- `web/`: the page. It computes nothing: every number carries the replay
  field it came from, and `web/check_replay.py` compares each with the file.
- `experiments/n5_results.py`: N5's results for the page, computed from the
  sweep file into `web/replays/n5_results.json` and checked the same way.

![N6 page](documentation/figures/n6_demo.png)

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
- N5's sensor-error sweep (0.5x, 1x, 2x), which H5.9 left for later
- maneuver funnels on a speed and mass grid (N7 built cruise speed at two
  masses); angular gusts (sized and left out, model sec. 4.1)
- the tactical level: intruders with Markov intent, IMM tracking, tactical
  EFE, the encounter-cost link to the mission level (N8)
- the reflex level: hazard beliefs, wind-shear cells, precision
  arbitration, the emergency repertoire, the link from above (N9)
- fixtures for scenes 5 and 6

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
    python ../tools/n8_measurements.py climb   # altitude steps on the 6-DOF model, behind rulings bg and bh
    python -m experiments.n5_sweep score   # score the N5 sweeps (seconds)
    python -m experiments.n5_results # N5's results for the page
    python -m demos.demo_n6 --serve  # build the replay page and open it
    python ../web/check_replay.py    # check the page in a browser (needs playwright)
    python ../tools/n6_mutants.py    # each N6 test catches a deliberate defect (about 10 min)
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
