# Handoff: N5 run 3 in progress, N7 next (Dec 20 2026)

Read this first. Earlier handoffs are in git history (`b546d11` for the
N6/N6b Flight lab, `039b6fd` for the Dec 19 realignment).

The project is defined by the original spec ("Spec: Active inference for
GPS-denied reconnaissance", Dec 18 2026) and by
[mathematical_model.md](mathematical_model.md), whose sec. 11 records every
accepted departure from it (rulings a to am). Where this file and the spec
disagree, the spec wins unless a ruling says otherwise.

**Where things stand, in one paragraph.** N1 to N4 are done. N5's spec
sweeps are pre-registered as H5.9 and the third run of sweep A is running
on Daniel's laptop (114 of 800 missions at 09:44 Dec 20, about 7 hours in
all); runs 1 and 2 were stopped by defects found on the way (rulings al and
am) and are archived. N6 waits for N5's results. **N7 starts now, alongside
N5** (decision below). N8 and N9 follow the spec.

## The Dec 19 realignment (why the roadmap reads as it does)

A review on Dec 19 2026 found three drifts:

1. **N5 was marked done without the spec's N5 acceptance tests.** The
   spec asks for paired runs across the sweeps (wind, GPS-denial size and
   flow dropout, sensor error), at least 50 seeds per primary cell,
   bootstrap confidence intervals on paired differences, medians and the
   worst decile, and a test that CE mission failures rise with wind. What
   ran was 20 generated scenarios with wind as drawn, scored by sign tests
   (H5.5 to H5.8), plus fixture scenes at 10 seeds (H5.1 to H5.4, H5.6).
2. **N6 built an exploratory lab instead of the spec's N6.** There is no
   replay schema 1.0 and no `interface/replay.py`. The page's recordings
   come from a second planner (`play_planner.py`) with timed search windows,
   not from the planner N5 measured, and it added an agent the spec does
   not have (`full_early`, "Early credit"). Play mode reimplements the model
   in JavaScript.
3. **The roadmap shrank.** The previous handoff listed N7 as "vertical
   gust", N8 as "intruder motion" and N9 as "microburst cells". In the spec,
   N7 is the 6-DOF model, N8 is the tactical level and N9 is the reflex
   level. The three-level hierarchy is the thesis of the project. The
   definitions below are the spec's.

Each step that produced these drifts was locally justified. The guard
against it happening again is the acceptance checklist below: every
milestone is checked against the spec's own tests before it is called done.

## Status

| Stage | Spec state | Notes |
|---|---|---|
| R1 | done | rulings a to i |
| N1 aircraft and world | done | |
| N2 navigation filter | done, two tests amended | a (orbit test), m (NEES: never overconfident) |
| N3 search map | done, model amended | o, p (footprint geometry, quadrature) |
| N4 mission EFE | done, scene tests mostly fail | see checklist; failures are recorded as strict xfails |
| N5 mission comparison | **partial** | H5.1 to H5.8 done; H5.9 (spec sweeps) pre-registered; sweep A run 3 running, sweep B after it |
| N6 viewer and page | **not done to spec; waits for N5** | exploratory Flight lab exists; to be pared to its visual layer, then rebuilt on schema 1.0 |
| N6b play mode | **parked** | not in the spec; archived with the exploratory lab |
| N7 6-DOF dynamics | **next, alongside N5** | plan below; config already holds the generic coefficients and scaled inertias |
| N8 tactical level | not started | spec definition below |
| N9 reflex level | not started | spec definition below |

## Spec acceptance checklist

Status words: **pass**, **pass (amended: ruling)**, **fail (recorded)**,
**open**. A recorded failure is a result, not a defect, and is never tuned
away (spec rule 8).

### N1
- [pass] Turn radius V^2/(g tan phi) within 0.5%
- [pass] Wind triangle closes
- [pass] Dryden spectra within 10%
- [pass] Fuel flow rises with airspeed above min-power speed and with bank
- [pass] Sensor error statistics over 10,000 samples
- [pass] GPS unavailable inside jammed zones only

### N2
- [pass] Straight flight, flow only: wind-bias covariance stays above floor
- [pass (amended: a)] After one orbit, shrinks 10x. Heading bias b is
  unobservable to flow on every path, so flow-only flight never gains
  information about b; the 10x shrink is tested for an orbit with GPS.
- [pass (amended: m)] NEES: never overconfident, with a 25% conservatism guard
- [pass] Covariance grows on entering a zone, collapses within 10 s of exit
- [pass] F equals surprise to 1e-8

### N3
- [pass] Zero position uncertainty matches hand Bayes
- [pass] Attribution under uncertainty matches Monte Carlo within 1%
  (exact footprint geometry replaced sigma points, rulings o and p)
- [pass] Wider ellipse spreads a detection, total information falls
- [pass] Summed Bernoulli VFE equals summed surprise

### N4
- [pass] G equals the sum of its terms; decomposition identities hold
- [pass (amended: u)] Gaussian IG of a planned path matches a full EKF run (two tiers)
- [fail (recorded)] "calibrate at the edge": the full agent orbits before
  entering. 0/10 at gamma 64. Scene 1 appears instead in H5.6 as stepping
  out of a denied launch zone to calibrate under GPS (full 40/40, CE 0/40).
- [partial] "landmark detour": 6/10 with flow, 4/10 without; covariance-
  driven in every case
- [pass (amended: b)] Nav IG is zero when w, b and k are known and fixed
- [pass] Discrete search terms match pymdp to 1e-8

### N5 (open)
- [open, pre-registered as H5.9] At least 50 seeds per primary cell; bootstrap CIs on paired differences
- [open] Each hypothesis reported as supported, not supported, or inconclusive
  (done for H5.1 to H5.8; to do for the sweeps)
- [open] CE mission failures rise with wind speed (expected; reported either way)

### N6 (open)
- [open] Every number on the page traces to a replay field
- [open] Each scene button lands on the frame its text describes
- [open] Works at phone width with no script errors

### N7, N8, N9 (open)
All tests as listed in the spec.

## N5: what is running and what to do when it finishes

### What H5.9 is

The spec's sweeps, under ruling ak: 90-minute missions on a scenario
family (`generate_crossing`, layout `inside`) with one jammed zone two
cells from base, the intel inside it, and threats on or beyond its edge.
12 cells (sweep A: wind 0, 10, 20, 25 m/s at a 20 km zone and 20% flow
dropout; sweep B: zone 15, 20, 25 km x dropout 0, 20%, 50% at 20 m/s),
seeds 0 to 49, four agents paired by seed, bootstrap 95% intervals,
medians and worst deciles. H5.9-M (the full agent's median time in zone
at least 5%) gates every cell. Primary hypotheses: a, CE failures rise
with wind (the spec's N5 test); b, risk under the covariance cuts threat
dwell when denial is hard (CE minus goal-only); c, the information terms
pay in search when denial is hard (full minus goal-only, H5.8's open
question). Full text: `hypotheses.md`, "N5 sweeps. H5.9".

### Why sweep A is on its third run

- **Run 1 (complete, scored, superseded):** H5.9a came out reversed
  because every 0 m/s failure was a guidance defect. Pure pursuit at
  goto_bank (turn radius about 1.9 km) orbits a target inside its turning
  circle and never meets the 400 m arrival radius in still air
  (**ruling al**). Archived: `results/n5_sweep_h59_run1_pre_al.jsonl`.
- **Run 2 (stopped at 239, not scored):** a pilot seed showed agents
  burning fuel on straight transits late in missions. Cell values ignored
  threats, so cells under threats inflated the fuel shadow price and the
  return forfeit (**ruling am**: cell values pay the threat exposure of
  sweeping them). Archived: `results/n5_sweep_h59_run2_partial_pre_am.jsonl`.
- **Before run 3:** pilot seed 1001 at 0 and 25 m/s found that al's first
  version flipped between running out and pursuing under estimate noise
  (**al revised**: decide the run-out once per goto). A built
  `hard_corner` scenario found nothing further.
- Each amendment was written into `hypotheses.md` before the next run.
  Design, seeds and hypotheses are unchanged since the pre-registration.

### When run 3 finishes

1. The runner prints its score. Then score H5.9-M and H5.9a by hand as in
   the run-1 record in `hypotheses.md` (paired failure difference, 25
   minus 0 m/s, bootstrap CI). H5.9b and c need sweep B.
2. Commit `results/n5_sweep_h59.jsonl` (it is local to the laptop until
   then).
3. Run sweep B: `python -m experiments.n5_sweep 50 4 B` (about 19 hours on
   4 processes; 6 processes may cut it 20 to 30%). Score once, after all
   of B's cells are done (no peeking).
4. Write N5 up honestly, including runs 1 and 2. Then N6.

### Tools built for N5 (use them for every level)

- `experiments/n5_compare.py`: re-fly one seed with all four agents and
  draw tracks, beliefs, 95% ellipses, swept cells, targets, position error
  and fuel. Checks the re-flight against the sweep record. Re-fly on the
  machine that ran the sweep (`-march=native` rounding).
  `python -m experiments.n5_compare z20_w25_d0.2 7`
- `experiments/n5_scenarios.py`: deliberately built scenarios, flown with
  `python -m experiments.n5_compare custom:hard_corner 0`.
- `tools/setup_windows.bat` and `tools/check_c.bat`: conda env with gcc,
  and a single-process rebuild of the C loops. Run `check_c.bat` after any
  change to `mission/*.c` and before a parallel run: four processes
  rebuilding at once on Windows can drop some to the NumPy path.

### What N5 taught about this codebase (guards for N7 to N9)

- **Every defect found was a mismatch between parts:** guidance against
  arrival radius, cell values against in-horizon costs, a noiseless model
  against noisy flight. Look for these first at every new boundary.
- **Pilot before any sweep:** fly a few seeds outside the sweep and one
  built hard case through the compare tool, and look at the pictures.
  Three defects were caught this way, each before it cost a night.
- **Tests must be able to fail:** the first regression test for al's
  revision passed on the old code too and was replaced. Run new tests
  against the previous commit (a `git worktree` makes this cheap).
- **Measured cost on the laptop:** 181 to 233 s per planning mission,
  about 2x the sandbox. Budget from that.

## Now: N7, alongside N5

### Why N7 now, before N6

The spec's dependency diagram: "N7 depends only on N1, so it can run
alongside." Its instruction 2 says to finish N1 to N6 first so the
mission level stands as a finished portfolio piece. That is scope
discipline, not a dependency. **Decided by Daniel, Dec 20 2026:** N6 waits
for N5's results (its scenes need them), so N7 proceeds now. N6 is still
release 1 and still comes before N8. N7 touches no mission-level code, so
it cannot disturb the running sweep. If N7 work needs any shared file
(`config.py`, `world/wind.py`), commit those changes only after the sweep
run finishes, so the code that produced the results stays the committed
code.

### What already exists

- `config.Aero`: the Beard and McLain Aerosonde coefficient set (lift,
  drag, pitch, roll, yaw, side force, control derivatives, stall blend),
  source "bm". `config.Limits`: bank, load factor, stall margin, surface
  limits (25 deg), surface rate (60 deg/s), servo time constant (0.05 s),
  throttle rate. All marked assumed with ranges.
- `config.derived()`: wing area from the Aerosonde aspect ratio at the
  Reaper span; inertias scaled by (m b^2): Jx 17,190, Jy 23,666, Jz 36,677,
  Jxz 2,510 kg m^2; stall speed at MTOW.
- `mathematical_model.md` sec. 3.4: quaternion attitude, the same
  parabolic polar as the 3-DOF model (which is what makes the agreement
  test meaningful), thrust T = min(P_avail, throttle P_avail) eta_prop / V_a,
  first-order servos with position and rate limits. Two consequences noted
  for N9: the roll mode is fast (about 0.2 s), so the "slow escape" comes
  from turn rate (about 5.5 deg/s at 103 m/s and 45 deg), not roll-in; and
  a 60 deg break turn at cruise speed is outside the stall margin at MTOW
  (`test_max_bank_turn_is_not_flyable_at_cruise_at_mtow`, which says N7
  checks it on the 6-DOF model).

### Deliverables and files (spec)

- `aircraft/dynamics6dof.py`: 12 states (position NED, quaternion,
  body velocities, body rates) plus actuator states; forces (lift, drag,
  side force, thrust, gravity) and moments from the derivatives; wind and
  turbulence through the air-relative velocity, so gusts make real force
  and moment disturbances; saturation logged. Same fuel model as the 3-DOF
  model (BSFC, eta_prop), so fuel flow can be compared.
- `aircraft/autopilot.py`: inner loops for attitude and airspeed hold,
  turning the 3-DOF commands (bank, airspeed) into surface deflections; a
  direct attitude and load-factor command path for the reflex level.
- Tests in `tests/test_n7_*.py`, written before or alongside the code.

### Acceptance tests (spec), each able to fail

1. Trim exists at cruise speed in level flight, surfaces inside limits.
2. Steady coordinated turns match the 3-DOF turn radius and turn rate
   within 2%, and its fuel flow within 5%.
3. Actuator saturation is detected and logged.
4. Energy is conserved within tolerance in gliding flight with zero drag
   (an integrator check).
5. Each emergency maneuver's precomputed funnel contains at least 95% of
   fresh Monte Carlo trajectories under turbulence.

Plus the existing MTOW finding: the 60 deg break turn at cruise and MTOW
stalls or breaches the margin on the 6-DOF model.

### Decisions to make early (rule them in sec. 11 before building)

- **Test 5 needs N9's repertoire.** The spec lists funnels under N7 but
  puts the six maneuvers (continue, break left, break right, pull up,
  descend, wind-shear escape) in `maneuvers.py`, an N9 file. Options:
  build the six as closed-loop autopilot modes in N7 and the funnel
  machinery with them; or close N7 on tests 1 to 4 and move test 5 to N9
  as a ruling. Recommendation: build the repertoire and funnels in N7,
  because they test the dynamics and autopilot more than the reflex
  logic, and N9 then only has to look them up.
- **Altitude in the agreement test.** The 3-DOF model flies at fixed
  altitude. A steady coordinated level turn on the 6-DOF model needs a
  pitch or altitude loop the spec does not list (it names attitude and
  airspeed hold). Name it and state it in the model doc.
- **Integrator and rate.** The reflex level runs at 50 to 100 Hz; the
  servo constant is 0.05 s. RK4 at 100 Hz or finer; the energy test says
  whether the step is small enough.
- **Turbulence for funnels.** The existing Dryden model is linear gusts
  at the 3-DOF level; say whether angular gust components are included and
  why (rule 4: name the decision it changes).
- **Compute.** The spec keeps 6-DOF to N9's 60 to 120 s encounters and a
  few page missions. Funnels are precomputed offline. Do not plan 6-DOF
  full-mission sweeps.

### Pilot check for N7

Before calling N7 done: plot a few maneuvers and a steady turn against
the 3-DOF prediction (the compare-tool habit), including one at MTOW and
one in 25 m/s wind with turbulence.

## Then: N6 rebuilt on its visual layer

Before paring down, tag the current main as `n6-exploratory` so nothing is
lost.

**Keep (the visual layer):**
- `web/flight.js` map rendering: zones, threats, landmarks, true and
  believed tracks, the 95% position ellipse, wind arrow, search heat map,
  timeline scrubbing. Its decision panel is rewired to schema 1.0.
- `web/lab.css` and the page shell in `web/replay.html`.
- `web/check_replay.py`, the Playwright browser check.
- `demos/demo_n6.py` as the page builder, rewritten to read schema 1.0.

**Retire to the tag (not deleted from history):**
- `mission/play_planner.py` and the `information="before_last_sweep"`
  option in `mission/planner.py` (`full_early`, Early credit).
- Play mode: `web/play*.{html,js,css}`, `web/play-model.js`,
  `web/play-data/`, `web/check_play.cjs`, `web/compare_play.cjs`,
  `demos/play_export.py`, `demos/play_decisions.py`,
  `tests/test_play_*.py`.
- The Information cost and Early credit views: `web/cost.*`,
  `web/policy.js`, `demos/compare_information.py`.
- Recordings made by the teaching planner: `web/traces/` (including
  `three-move/`). The page's recordings are regenerated from the N5
  mission planner.
- Docs: `early-credit.md`, `information-cost.md`, `play.md`,
  `play-check.md`, `n6_review.md`, and the N6b section of `plan.md`.

Confirm each file's role when paring; some shared helpers (for example
`web/recordings.js`) may be needed by the kept viewer.

**Build (spec N6):**
- `python/interface/replay.py`: schema 1.0 writer and reader. Streams:
  truth (2 Hz), mission (per decision: nav mean and covariance, sparse
  search map, top plans with every G term, baselines' picks), free energy
  (per update: F, complexity, accuracy, surprise). Tactical and reflex
  streams are defined in the schema and empty until N8 and N9.
- The page: scenes 1 to 4 as fixtures with jump buttons, each reporting
  what actually happened, including failures. Scene 1 shows H5.6's
  step-out (the orbit form never occurred). Scene 4 shows H5.4's stated
  null (CE did not run short). Scenes 5 and 6 appear as stated limitations.

N6 is release 1. It comes after N5's results and before N8.

## Then: N8 and N9 as the spec defines them

N7 (above) is where the vertical gust belongs.

**N8, tactical level**: intruders with Markov intent; one IMM per intruder
(tested against brute-force mode-sequence enumeration, tolerance per ruling
i); tactical EFE over 3-segment plans with separation risk, path deviation,
fuel and intent information gain; the Gamma-Poisson encounter-cost report
to the mission level; the rule-based and most-likely-intent baselines; the
"keep it in view" fixture; the upward-link ablation.

**N9, reflex level**: conflict and wind-shear hazard beliefs (F-factor),
precision arbitration with hysteresis (sec. 8, ruling h), the six-maneuver
repertoire on the 6-DOF model with funnel lookup, detected versus inferred
triggers, the detection-only and no-reflex baselines, the onset-time sweep,
the ROC study, the "inferred dodge" fixture, the downward-link ablation.
Microburst cells belong here.

## Open questions

Carried from N5, to take up after the sweeps:

1. Balance of epistemic and pragmatic value (H5.8; H5.9c tests it where
   denial is hard).
2. Repeat sweeps at about 30% (H5.8c), not yet diagnosed since aj.
3. H5.6 follow-up: the price of calibration needs a wider zone and an
   any-exit measure.
4. H5.4 and H5.6 were fixture-only; generated-map versions not run.

Found on Dec 20, recorded, not acted on:

5. **Threat cost is a flat 2 nats/min** (assumed, range 0.5 to 5). One
   minute inside equals two thirds of a detection, and agents knowingly
   clip threat edges for a few seconds while sweeping beside them. A
   constant hazard makes a linear log-survival cost, but its size should
   scale with what is at stake (the rest of the mission plus the
   aircraft). A structural ruling after H5.9 and before N8, where hazards
   are the subject.
6. **Position uncertainty stays near 80 m** even at 50% flow dropout,
   against threats kilometres across, so H5.9b's effect may be small at
   the mission level. If so, frame it as a finding: the belief-aware risk
   case is expected to be strong at the tactical level, where intruder
   uncertainty is large relative to separation.
7. **The lawnmower never reaches the zone in 90 minutes** in the crossing
   family (it sweeps rows from base, as the spec defines it). State this
   when reporting the planners against it.
8. **The Orbit primitive ends on an absolute turn sum**, so heading
   jitter can end orbits slightly early (al made the goto backstop signed;
   Orbit was left alone).
9. **The lawnmower's edge-cell sweep in 25 m/s wind took 632 s** (lane
   turns blown about at the map edge; predates al).
10. **Precision is fixed (gamma 64 with a habit prior, ruling ab).** N9's
    job is precision arbitration, so expect to revisit how it is set.

Before N8, also write **one table of preferences and costs shared by all
three levels**, in the same units, and a consistency test for each link
between levels (for example: the encounter cost the tactical level
reports upward matches what it then incurs). N5's defects were all
mismatches at boundaries.

## Running locally (Windows, dell5410)

From a Miniconda prompt:

```
conda create -n recon python=3.11 numpy scipy matplotlib pytest
conda activate recon
cd %USERPROFILE%\Desktop\active-inference-recon\python
set OMP_NUM_THREADS=1
python -m pytest -q -m "not slow"
```

- Optional outside check: `pip install --no-deps inferactively-pymdp==0.0.7.1`
  (no torch).
- C hot loops: the planner compiles `mission/*.c` with `gcc` on first use
  and falls back to NumPy (about 2.5x slower) if `gcc` is not on PATH.
  On the laptop, `tools\setup_windows.bat` installed conda-forge's
  MinGW-w64 gcc 16.2 into the `recon` env; the loaders use `$CC`
  (`x86_64-w64-mingw32-gcc.exe` there) and link libgcc statically on
  Windows. `tools\check_c.bat` rebuilds and reports all three loops.
- Runners use `multiprocessing.Pool`; the second argument is the process
  count, for example `python -m experiments.n5_grid 20 4`. Every runner
  appends one JSON line per mission and resumes, so long runs can be
  stopped and restarted.
- In PowerShell use `$env:OMP_NUM_THREADS=1` instead of `set`.

| What | Command (from `python/`) | Cost (2 cores) |
|---|---|---|
| Fast tests | `python -m pytest -q -m "not slow"` | about 2 min |
| Slow tests | `python -m pytest -q -m slow` | about 10 min |
| N4 scenes | `python -m experiments.n4_scenes 10 2` | about 30 min |
| H5.1 to H5.3 | `python -m experiments.n5_scenes 10 2` | about 10 min |
| H5.4 | `python -m experiments.n5_headwind 10 2` | about 35 min |
| H5.6 | `python -m experiments.n5_denied 10 2` | about 8 min |
| H5.8 grid | `python -m experiments.n5_grid 20 2` | about 2.5 h |
| H5.9 sweep A | `python -m experiments.n5_sweep 50 4 A` | about 7 h (laptop, 4 processes) |
| H5.9 sweep B | `python -m experiments.n5_sweep 50 4 B` | about 19 h (laptop, 4 processes) |
| Score H5.9 | `python -m experiments.n5_sweep score` | seconds |
| Re-fly one seed | `python -m experiments.n5_compare <cell> <seed>` | about 4 min |

Reproducing earlier stages: `time_cost="constant"` and `commit_bonus=0`
reproduce N4's decisions exactly; `detect_new_only=False`,
`timeliness_mode="rate"`, `togo_charges_sweep=False` and
`return_forfeit=False` restore earlier N5 behaviours one at a time.
Missions are deterministic by seed given the same code; the C and NumPy
paths agree to about 1e-9 relative.

## N5 results so far

| Hypothesis | What | Result |
|---|---|---|
| H5.1 | threat_drift: CE drifts into the threat, full does not | supported (6/10 vs 0/10) |
| H5.2 | full avoids it; covariance drives the Landmark | first clause supported; second not (IG_nav drives it) |
| H5.3 | mirror control: no exposure | supported |
| H5.4 | headwind_graded: shadow price rises; no fuel failures | supported (median 9.4x; null holds) |
| H5.5 | generated maps, before ag to aj | search-layer defects found |
| H5.6 | scene 1: step out of a GPS-denied launch zone to calibrate | full 40/40, CE 0/40; cutoff measure met only as written |
| H5.7 | re-run after ah, ai | 57% repeat sweeps (aj found) |
| H5.8 | re-run after aj | planners beat the lawnmower; full 30 < CE 38 < goal-only 39 targets (not significant at 20 scenarios); 30% repeats |
| H5.9 sweep A, run 1 | before al | H5.9-M passed; H5.9a reversed by the orbit-lock defect; superseded |
| H5.9 sweep A, run 2 | before am | stopped at 239 of 800, not scored |
| H5.9 sweep A, run 3 | al (revised) and am | running |

Rulings during N5 (sec. 11): v to am, all accepted (ak to am on Dec 19
and 20). Summaries are in the
model document; the previous handoff at `b546d11` lists them one by one.

## Working conventions

- Each milestone ends with: its spec acceptance tests checked in the list
  above, tests passing, a demo script, a diagnostic figure (look at it
  before shipping), a README update, and a short note of what surprised
  you.
- Every parameter in `config.py` is marked `public` (cited), `setting`, or
  `assumed` with a range. A test enforces this.
- Hypotheses go in `hypotheses.md` before the run and are committed first.
  A failed prediction is reported, not tuned. When a spec test is wrong,
  amend it in sec. 11 and ask Daniel to rule.
- Nothing new enters the main line unless it serves a spec milestone.
  Side experiments get their own branch and do not feed the page.
- Generated maps, not fixtures, are the test of search behaviour.
- Daniel's style: no em dashes, en dashes or curly quotes; straight quotes
  and hyphens. Push back with full weight. Report failures plainly.
