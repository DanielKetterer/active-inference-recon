# active-inference-recon

A Reaper-class fixed-wing UAV agent that flies a reconnaissance mission
through GPS-denied zones. Every decision, from mission routing to sub-second
hazard response, comes from active inference, and a browser replay will show
why each one was made. This is the successor to the active-inference maze
project: Python computes, the page replays.

## Status

**R1 (reading check, before any simulation code).** This stage contains:

- `documentation/mathematical_model.md`: every equation the code will
  implement, the findings from checking the spec, and the departures from
  the spec that await a ruling (sec. 11).
- `python/config.py`: every parameter, each marked `public` (cited),
  `setting` (a scenario choice from the spec) or `assumed` (with a sweep
  range). Derived quantities come from `derived()`.
- `python/analysis/observability.py`: the navigation model's observability
  check.
- Tests for all of the above.

Milestones N1 to N9 follow the spec, starting after the R1 review.

## Run

    cd python
    python -m pytest -q          # 27 tests
    python config.py             # derived aircraft quantities and provenance counts
    python -m analysis.observability

NumPy and SciPy only. No torch, no GPU.

## Data sources

Only public material is used:

- the U.S. Air Force MQ-9 fact sheets for mass, size, power and speeds
- the Beard and McLain Aerosonde nondimensional coefficients (values only)
- MIL-F-8785C for the Dryden turbulence
- NASA TM-100632 (Oseguera and Bowles) for the microburst model

No code, data or parameters from sponsored research are used. The aircraft
is Reaper-class in mass, size and speed, and generic in its aerodynamics.
