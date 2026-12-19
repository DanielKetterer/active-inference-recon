# active-inference-recon

A Reaper-class fixed-wing UAV agent that flies a reconnaissance mission
through GPS-denied zones. Every decision, from mission routing to sub-second
hazard response, comes from active inference, and the Flight lab shows how the aircraft weighs
learning against mission outcomes and costs. This is the successor to the active-inference maze
project. Python records the agent flights. Play mode runs the aircraft and
belief updates in the browser.

## Status

| Stage | State |
|---|---|
| R1: reading check | done; all departures from the spec accepted (model sec. 11) |
| N1: aircraft and world | done |
| N2: navigation filter | done (NEES criterion ruled: never overconfident) |
| N3: search map | done |
| N4: mission EFE | done; rulings r to ab recorded (model sec. 11); scene results at gamma 4 and gamma 64 in `hypotheses.md` |
| N5: mission comparison | done: H5.1 to H5.8 run (`hypotheses.md`); rulings ac to aj; planners beat the lawnmower (H5.8); the full agent finds fewer targets than goal-only and CE |
| N6: browser replay | Flight lab and run archive available. [Coverage and limitations](documentation/n6_review.md) |
| N6b: play mode | four playable missions. [Rules and verification](documentation/play.md) |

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
- the vertical gust (N7)
- microburst cells (N9)
- intruder motion (N8)
- fixtures for scenes 5 and 6

## Play a mission

From `python/`, run `python -m demos.demo_n6` and open `out/n6/index.html`.
Choose **Play** or use the `#play` link. The page is self-contained. Select
a direction or neighboring square, read the forecast, then click **Fly**.
Use Sweep in a promising square. Return before you spend your reserve.

Each of four seed-0 missions gives you up to 12 decisions. At debrief, compare
your track with Full, Goal-only and CE. Drag the timeline to see how each
pilot spent the same amount of time. [Rules and verification](documentation/play.md)
describes the shortened flights, scoring and checks against Python.
The [planning check](documentation/play-check.md) shows how the 12-move
limit and fuel needed to fly home change which searches are worth taking.

## Flight lab

From `python/`, run `python -m demos.demo_n6` and open `out/n6/index.html`
in a browser. The standard-library exporter embeds six recorded teaching
flights and a separate historical archive. Rebuilding uses the checked-in
traces without running a mission.

Select **Before GPS** and press Play. Full values learning directly.
Goal-only learns from the same kinds of sensors but gives learning no
separate bonus. At 01:50 Full gets a brief fix during a camera sweep.
Read the position spread and the actual error separately, then compare
fuel used by the two aircraft. Could better bearings change the next move
enough to justify the cost?

The forecast compares two plans at the inspected agent's last decision.
The map and timeline show what followed. Use left and right arrows to
step through decisions and Space to play or pause on the page. The slider
supports arrows, Home and End. The second lesson follows camera searches.
Comparison, Sweeps and Decisions retain the N4/N5 archive. See
[coverage and limits](documentation/n6_review.md).

## Run

    cd python
    python -m pytest -q              # all but the scene protocol, about 9 min
    python -m pytest -q -m "not slow"   # skip the 50-seed runs and the N4 flights
    python -m pytest -q -m scene     # N4 scenes, about an hour on two cores
    python -m demos.demo_n1          # the N1 flight and figure
    python -m demos.demo_n2          # the filter, plus 50-seed consistency (about 30 s)
    python -m demos.demo_n3          # the same sweep with a tight and a wide belief
    python -m demos.demo_n4          # the agent flies calibrate_edge_noflow for an hour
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
