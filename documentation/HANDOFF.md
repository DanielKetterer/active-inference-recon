# Handoff: N6 next, sweep B running, N7 done (Dec 20 2026)

Read this first. Earlier handoffs are in git history (`b546d11` for the
N6/N6b Flight lab, `039b6fd` for the Dec 19 realignment).

The project is defined by the original spec ("Spec: Active inference for
GPS-denied reconnaissance", Dec 18 2026) and by
[mathematical_model.md](mathematical_model.md), whose sec. 11 records every
accepted departure from it (rulings a to am). Where this file and the spec
disagree, the spec wins unless a ruling says otherwise.

**Where things stand, in one paragraph.** N1 to N4 are done. N5's spec
sweeps are H5.9: sweep A's third run is complete and scored (H5.9-M passed;
H5.9a null, no planning agent failed in any wind), and sweep B runs next on
Daniel's laptop (about 19 hours), scored once when complete. N7 is done and
merged (PR #2). **N6 is the next build**: most of it can be built while B
runs, on a branch that merges after B's results are committed (plan below).
N8 and N9 follow the spec, after N6 (release 1).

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
| N5 mission comparison | **partial** | H5.1 to H5.8 done; H5.9 (spec sweeps) pre-registered; sweep A run 3 scored (H5.9-M passed, H5.9a null); sweep B next |
| N6 viewer and page | **next (plan below)** | built on branch `n6-replay` while sweep B runs; merges and releases after B is scored |
| N6b play mode | **parked** | not in the spec; archived with the exploratory lab |
| N7 6-DOF dynamics | **done, merged Dec 20 (PR #2)** | rulings an to ax; mission behaviour unchanged (same mission flown on both commits: identical) |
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

### N7 (branch `n7-6dof`, Dec 20 2026)
- [pass] Trim at cruise, level flight, surfaces inside limits (both masses)
- [pass] Steady coordinated turns: radius and rate within 2% (+0.9 to +1.1%,
  -0.9 to -1.1%), fuel flow within 5% (-0.1 to -0.3%); 30 and 45 deg, both masses
- [pass] Actuator saturation detected and logged
- [pass] Energy conserved in a zero-drag glide (1e-11 at 0.01 s)
- [pass (method: aw)] Funnels contain >= 95% of fresh runs: 0.983 to 0.995
  under moderate, 1.000 under light and calm; six maneuvers, two masses
- [pass] R1 finding on the 6-DOF model: the 60 deg break turn at MTOW sinks
  on the stall margin; at closure mass it holds
- Each test catches a deliberate defect: `tools/n7_mutants.py` (11 of 11)

### N8, N9 (open)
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

### When run 3 finished (done Dec 20: steps 1 and 2)

1. The runner prints its score. Then score H5.9-M and H5.9a by hand as in
   the run-1 record in `hypotheses.md` (paired failure difference, 25
   minus 0 m/s, bootstrap CI). H5.9b and c need sweep B.
2. Commit `results/n5_sweep_h59.jsonl` (it is local to the laptop until
   then).
3. (Started Dec 20, evening.) Run sweep B: `python -m experiments.n5_sweep 50 4 B` (about 19 hours on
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

## N7: done (merged Dec 20, PR #2)

Files: `aircraft/dynamics6dof.py`, `aircraft/autopilot.py`,
`aircraft/maneuvers.py` (repertoire and funnels, ruling aq),
`world/gust3d.py`, `tests/test_n7_*.py`, `experiments/n7_funnels.py`,
`demos/demo_n7.py`, `tools/n7_mutants.py`. Model sec. 3.4 describes it as
built; rulings an to ax in sec. 11; numbers in the milestone notes. The
merge left mission behaviour unchanged: one 20-minute crossing mission
flown on both commits gave identical positions, fuel and decisions.

**Carry into N9 (measured, model sec. 3.4):** roll-in is fast (90% of 45 deg
in 1.25 s) and aileron-limited for about 0.5 s in a break; at MTOW the break
turn sinks about 47 m in 10 s; funnels depend on mass, so N9 needs a mass
and speed grid (cost about 7 s per funnel); `fly_maneuver` takes a
`wind_ned` argument for microburst work; precision arbitration will hand a
maneuver name to `maneuvers.command_fn`.

**Guards that worked (add to the N5 list):** a test that flies the same
command through both models across the boundary; a mutation script for
each new test file; look at the roll-in, not only the steady state; before
merging anything that touches files the sweep imports, fly one mission on
both commits and compare.

## Now: N6, viewer and page (release 1)

Spec deliverables: replay schema 1.0, the viewer, the portfolio page with
the six scenes. Spec tests: every number on the page traces to a replay
field; each scene button lands on the frame its text describes; the page
works at phone width with no script errors.

### The branch rule while sweep B runs

Sweep B imports the mission code from the commit Daniel pulled (`1e75380`
or later). N6 adds logging hooks to mission and estimation code, so:

- Work on a branch, `n6-replay`. Nothing merges to main until B's results
  are committed.
- Every hook is read-only. Before merging, fly one mission on main and on
  the branch with `tools/same_mission.py` (same scenario and seed,
  `decide="sample"`) and require IDENTICAL: positions, fuel and decisions
  (the decisions' wall-clock `time` is ignored). Add that as a test: replay recording on and off must not change
  a mission.
- Caution already in the code: `sim/mission.py` calls
  `agent.ekf.predict_to(t)` when it logs (every `log_every` s). It is part
  of the sweep's behaviour, so leave it; but no new hook may call into the
  filter or the planner. Read what is there, never advance it.

### Order of work

1. **Tag** current main as `n6-exploratory` (the retire list below lives on
   in the tag). Branch `n6-replay` from main.
2. **Pare down** per the keep and retire lists. Confirm each file's role
   first; run the fast suite after.
3. **Schema 1.0** (`python/interface/replay.py`; the package does not
   exist yet): writer and reader, version field, one stream per level at
   its own rate on one clock. Truth 2 Hz; mission per decision (nav mean
   and covariance, sparse search map, top plans with every G term, the
   baselines' picks, inter-level messages); free energy per update (F,
   complexity, accuracy, surprise per belief); tactical and reflex defined
   and empty. Tests: round trip, version check, stream rates, sparse map
   round trip, empty streams present, and the on/off identity test above.
   - Free energy: `nav_ekf.update` and `search_map` already compute F,
     complexity, accuracy and surprise per update, but nothing keeps them.
     The hook appends the returned dict to a list the recorder owns.
   - The mission stream's pieces mostly exist in `fly_mission`'s output and
     `agent.decisions` (which hold `m`, `P`, `nodes`, `plans`, timing).
4. **Viewer rewire**: the kept `web/flight.js` reads schema 1.0. Its
   decision panel shows the top plans' G terms as stacked bars and the
   baselines' picks. The viewer computes nothing (spec rule).
5. **Scene pre-registration, before recording** (spec instruction 8): for
   each of scenes 1 to 4, write down in `hypotheses.md` (new section "N6
   scenes") the fixture, seed, agents, and a machine-checkable predicate
   for the frame its button lands on. Then record once. If a scene's event
   does not happen, the page says so; the scenario is not tuned.
6. **Page**: scenes 1 to 4 with jump buttons and short text reporting what
   happened, including failures and nulls; scenes 5 and 6 as stated
   limitations (N8, N9). Tactical inset and reflex strip present and empty,
   labelled as not yet built.
7. **The three spec tests** (below), each run against a deliberate defect
   (a mutation script like `tools/n7_mutants.py`).
8. **After B is scored and committed:** write N5 up honestly (runs 1 and 2
   included), put its results on the page, run the identity check, merge,
   publish. That is release 1.

### What can run now, and what waits for B

Now: steps 1 to 7. Scenes are fixture runs of the frozen mission code; they
do not depend on B. Waits for B: the N5 write-up and every N5 number on the
page, the merge, the release.

### How to make the spec tests able to fail

- **Every number traces to a replay field.** The viewer writes numbers only
  through one function that takes a field path and stamps it on the
  element (`data-field`). The Playwright check (extend `web/check_replay.py`)
  walks every text node containing a digit at several frames of each
  scene, requires a `data-field` on it or its parent, and compares the
  shown value with the replay at that frame (to display precision).
  Mutant: one hardcoded number in the page.
- **Each scene button lands on the frame its text describes.** Click each
  button, read the frame index the viewer reports, and evaluate the
  scene's pre-registered predicate on the replay at that frame (for scene
  1: the chosen primitive is the edge orbit and the zone entry comes
  after it). Mutant: an off-by-some frame index.
- **Phone width, no script errors.** Playwright at 375 x 812: zero console
  errors, no horizontal overflow, every scene button clickable and every
  stream rendered. Mutant: a script that throws on narrow screens.

### Decisions to rule early (ask Daniel; record in model sec. 11 from ay)

1. **Where the viewer lives.** The spec's layout says `viewer/`; the kept
   code is in `web/`. Recommendation: keep `web/` and record the
   departure, unless the portfolio site expects `viewer/`.
2. **The baselines' picks in the mission stream.** The spec wants them
   "from the same evaluations". Goal-only's pick can be read from the
   logged G terms (drop the information terms). CE evaluates with zero
   covariance, so its pick needs a second evaluation at each decision.
   Recommendation: run that second evaluation only when recording a scene
   (not in sweeps), and label it as such.
3. **Replay size for phones.** One JSON file per scene, columnar arrays,
   floats rounded to display precision plus one digit. Recommendation:
   budget about 3 MB uncompressed per scene (GitHub Pages gzips), and a
   test that fails above it.
4. **Where release 1 is published**: this repository's Pages or the
   portfolio site (`danielketterer.github.io`).
5. **What scene 4 shows.** It was meant as "CE runs short of fuel against
   an underestimated headwind". H5.4 (fixture) and H5.9a (sweep A) both
   came out null: CE never ran short. Recommendation: keep scene 4 as the
   headwind fixture and say plainly that CE did not run short, with the
   numbers. Do not hunt for a seed where it does.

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

**Facts the scene text needs:** scene 1 shows H5.6's step-out (the orbit
form never occurred); scene 4 shows the null above; scenes 5 and 6 are
stated limitations until N8 and N9.

N6 is release 1. N8 starts after it.

## Then: N8 and N9 as the spec defines them

N7 (above) built the vertical gust.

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
| N7 funnels | `python -m experiments.n7_funnels` | about 90 s |
| N7 demo figure | `python -m demos.demo_n7` | about 30 s |
| N7 mutants | `python ../tools/n7_mutants.py` | about 1 min |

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
| H5.9 sweep A, run 3 | al (revised) and am | complete, scored Dec 20: H5.9-M passed, H5.9a null |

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
