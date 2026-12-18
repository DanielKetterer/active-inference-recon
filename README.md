# active-inference-recon

A Reaper-class fixed-wing UAV agent that flies a reconnaissance mission
through GPS-denied zones. Every decision, from mission routing to sub-second
hazard response, comes from active inference, and a browser replay will show
why each one was made. This is the successor to the active-inference maze
project: Python computes, the page replays.

## Status

| Stage | State |
|---|---|
| R1: reading check | done; all departures from the spec accepted (model sec. 11) |
| N1: aircraft and world | done: 80 tests passing |
| N2: navigation filter | next |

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

`documentation/milestone_notes.md` records what each milestone built, what
it left out, and what surprised me.

Not yet built, as stated limitations:

- the agent itself (N2 onward)
- the vertical gust (N7)
- microburst cells (N9)
- intruder motion (N8)
- fixtures for scenes 5 and 6

## Run

    cd python
    python -m pytest -q              # 80 tests, about 7 s
    python -m demos.demo_n1          # the N1 flight and figure
    python config.py                 # derived aircraft quantities and provenance counts
    python -m analysis.observability

NumPy, SciPy and Matplotlib only. No torch, no GPU.

## Data sources

Only public material is used:

- the U.S. Air Force MQ-9 fact sheets for mass, size, power and speeds
- the Beard and McLain Aerosonde nondimensional coefficients (values only)
- MIL-F-8785C for the Dryden turbulence
- NASA TM-100632 (Oseguera and Bowles) for the microburst model

No code, data or parameters from sponsored research are used. The aircraft
is Reaper-class in mass, size and speed, and generic in its aerodynamics.
