# Handoff: starting N5 in a new conversation (Dec 18 2026)

## Where things stand
- Repo: https://github.com/DanielKetterer/active-inference-recon, branch `main`.
- Done: R1, N1, N2, N3, **N4 (mission EFE)**. Fast suite:
  `cd python && python -m pytest -q -m "not slow"`. Slow adds the 50-seed
  runs and the N4 tier-2 flights (about 9 min). `-m scene` runs the N4
  scene protocol (about an hour; failures there are recorded hypotheses,
  marked strict xfail).
- Next: **N5, mission comparison**. Rulings ac to af are in (scene 1 cut;
  U_detect for every agent; fixtures `threat_drift`, `threat_drift_mirror`,
  `headwind_fuel_graded`). H5.1 to H5.5 are pre-registered in
  `hypotheses.md`; H5.1 to H5.4 have been run (results there). The
  lawnmower baseline is built, both hot loops are in C (1.1 s per
  decision), and H5.5's grid is fixed (20 generated seeds, 4 agents).
  Pending for Daniel: whether scene 1, which occurred in threat_drift,
  is reinstated; H5.5 has run: the planners do not out-search the lawnmower
  (search-layer failures: re-sweeping, and wandering under a flat V_togo).
  ah ruled; ai (discounted timeliness) ruled Dec 19;
  H5.7 has run (a, b, c not supported; d supported). Proposal aj
  (U_detect counts only new detections) is pending; then a fresh
  pre-registered re-run. Remaining: run H5.5 (`python -m experiments.n5_grid`,
  about 3 core-hours), then N6 (release 1), then N6b, N7, N8, N9.
- **Rulings v to aa are recorded** (model sec. 11): v, w, x, y accepted as
  built; z built (fuel shadow price plus timeliness, tau 2 h); aa built as a
  ruled with ab: gamma 64, commit_bonus 6.4 (at gamma 4 the action
  marginal was nearly flat and the agent dithered). The N4 scene
  protocol was re-run at gamma 64 (hypotheses.md, second N4 results table):
  no orbits anywhere; the landmark detour appears in 10/20 runs, driven by
  the covariance; H4.5 now fails (strict xfail).
- The spec PDF is Daniel's ("Spec: Active inference for GPS-denied
  reconnaissance"). Attach it again in the new chat.

## Read first, in this order
1. `README.md`: status, layout, how to run.
2. `documentation/mathematical_model.md`: every equation. Sec. 6 is the
   N4 math. **Sec. 11 lists every departure from the spec and its ruling**
   (a to q). Treat it as binding.
3. `documentation/milestone_notes.md`: what each milestone built, and what
   surprised me.
4. `documentation/plan.md`: N6b, the play mode, added to the plan.

## Rulings so far (all recorded in sec. 11)
- a to i (R1): accepted as proposed. In particular:
  - Flow cannot see heading bias b, and the tests are amended to match.
  - Shear cells sit on the approach to base.
  - `coverage_fraction` = 0.25 is one aircraft's share of a multi-aircraft
    search, and the page says the others are not modeled.
  - Orbits fly at a 45 deg bank.
  - Precision arbitration is constant, so the page calls it a threshold.
- d: the Aerosonde coefficients are kept, except C_D_p, which is derived
  from the public max speed and power (0.0193).
- m (N2): the NEES criterion is **"never overconfident"**. A guard also
  fails if the filter becomes more than 25% conservative.
- N6b: turn-based play on the four mission scenes, using the same 13
  primitives, the belief view, and side-by-side agent replays. After
  release 1.

## What N5 must know (from N4)
- Read `documentation/hypotheses.md` (N4 results) and the N4 note in
  `milestone_notes.md` first. Scenes 1 and 2 did not happen as written.
  The agent calibrates at base by sweeping, and flies Landmark then Orbit
  inside zones. The threat term never engaged in the fixtures.
- **Compute is the N5 blocker.** About 3 s per decision; a 6 h mission is
  10 to 15 minutes of wall time; the spec's grid is about 100 core-hours.
  Profile first: the batched rollout (`mission/rollout.py`) is the hot spot
  now. The path loop is already in C (`mission/_path.c`).
- N5 hypotheses go in `hypotheses.md` before any comparison runs. A fixture
  that actually stages the landmark-detour scene would be one of them.
- `experiments/scripted.py` flies a fixed script while logging the
  planner's predictions; `sim/mission.py` takes an `agent=` and a `stop=`.

## What N4 had to know (kept for the record)
- **Scene 1 (calibrate at the edge) may not happen as written** (sec. 11 n
  and q). GPS and flow together fix b in straight flight, and any turn while
  GPS is up calibrates. The orbit matters when flow is unreliable and entry
  would be straight. Let the planner decide by information gain and report
  what it does. Do not tune the fixture until it orbits (rule 8).
- Candidate in the notes: a slow-cruise Transit. Every flyable speed is on
  the front side of the power curve, and 75 m/s uses 24% less fuel per km
  than cruise. Add it only if a decision needs it.
- Cell sweep time is 220 s, measured. At 25% coverage a mission is about
  6 h simulated, about 220k 3-DOF steps. **Time a decision early in N4**
  before fixing the N5 grid. Prefix sharing gives 2,379 primitive rollouts
  per decision.
- Pieces N4 should reuse:
  - `estimation/nav_ekf.py`: pure `predict` and `update`. Roll the
    covariance forward through planned paths with the measurements each
    path would get.
  - `SearchMap.expected_information(m, P)`: IG_search for one look.
    `SearchMap.coverage()` is about 1 ms per look on the raster route.
    Planning may need something cheaper.
  - `sim/flight.py`: the truth harness. Its test pilot reads truth, and the
    N4 agent must replace the pilot and never read truth.
  - `inference/free_energy.py`: carried over from the maze.
- The filter state is 8-dim:
  `[x, y, w'_x, w'_y, b, k, g'_x, g'_y]`. The wind and gust are held in the
  heading sensor's frame (w' = R(b) w). Use `nav_ekf.wind_world()` to
  display or score wind.
- pymdp 0.0.7.1 is for the outside check. Install it with `--no-deps`, as
  in the maze project. No torch.

## Working conventions
- Each milestone ends with: tests passing, a demo script, a diagnostic
  figure (look at it before shipping), a README update, and a short note
  of what surprised you.
- Every parameter in `config.py` is marked `public` (cited), `setting`, or
  `assumed` with a range. A test enforces this.
- Write each acceptance test so it can fail. When a spec test is wrong,
  amend it in sec. 11 and ask Daniel to rule.
- Daniel's style: no em dashes, en dashes or curly quotes; straight quotes
  and hyphens. Push back with full weight. Report failures plainly.
