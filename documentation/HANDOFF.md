# Handoff: back on the spec (Dec 19 2026)

Read this first. It replaces the N6/N6b Flight lab handoff, which is kept in
git history at `b546d11`.

The project is defined by the original spec ("Spec: Active inference for
GPS-denied reconnaissance", Dec 18 2026) and by
[mathematical_model.md](mathematical_model.md), whose sec. 11 records every
accepted departure from it (rulings a to aj). Where this file and the spec
disagree, the spec wins unless a ruling says otherwise.

## Why this rewrite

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
| N5 mission comparison | **partial** | H5.1 to H5.8 done; spec sweeps and statistics outstanding |
| N6 viewer and page | **not done to spec** | exploratory Flight lab exists; to be pared to its visual layer, then rebuilt on schema 1.0 |
| N6b play mode | **parked** | not in the spec; archived with the exploratory lab |
| N7 6-DOF dynamics | not started | spec definition below |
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

## Next: finish N5

### Why the sweeps come before anything else

The H5.8 headline (full 30 targets, goal-only 39, CE 38; CE lowest threat
dwell at 96 s) was measured where the belief barely matters. Across all 80
H5.8 missions there were no mission failures, every agent landed within
about 1 kg of its reserve, and landing error was about 2 m. The spec's
sweeps exist to find the regime where uncertainty costs something ("report
the worst decile, because the maze showed that information seeking pays
most in bad cases").

Do **not** revisit `pref_detect` or the information weights before the
sweeps. That would be tuning on the regime where information is least
expected to pay. If the full agent still trails after the sweeps, report it.

One structural question is worth a ruling after the sweeps, not before:
goal-only already gets the instrumental value of information (risk is
computed under the predicted covariance), so full minus goal-only isolates
the direct IG_nav bonus. Rulings r and w found log-det IG_nav is
scale-free and pays for shrinking uncertainty no decision needs.

### Ruling ak and H5.9 (Dec 19 2026): ready to run

Ruling ak is recorded in `mathematical_model.md` sec. 11 and H5.9 is
pre-registered in `hypotheses.md`. In short:

- 90-minute missions on a new scenario family, `generate_crossing`
  (layout `inside`): one jammed zone two cells from the base, the intel
  inside it, threats on or beyond its edge. Settings in `config.Sweep`;
  tests in `tests/test_n5_sweep.py`.
- Why this layout: on the plain generator, 90-minute missions barely
  entered a zone. With the intel behind the zone and threats on its core,
  the full agent flanked the zone under GPS (median time in zone 0 to 5%).
  With the intel inside, the pilot's median time in zone is 31 to 67%.
- 12 cells (sweep A: wind; sweep B: zone size x flow dropout), seeds 0 to
  49, four agents. Paired bootstrap intervals, medians and worst deciles.
- H5.9-M (time in zone >= 5%) gates every cell. Primary hypotheses: a,
  CE failures rise with wind (the spec's N5 test); b, the covariance in
  the risk terms reduces threat dwell when denial is hard; c, the
  information terms pay in search when denial is hard (H5.8's open
  question).

**Sweep A has been restarted twice (Dec 20).** Run 1 found a guidance
defect (ruling al: goto primitives orbit a target inside their turning
circle; at 0 m/s they never reach it), which reversed H5.9a. Run 2 was
stopped when a pilot seed showed that cell values ignored threats, which
inflated the shadow price and the return forfeit and made agents burn fuel
on transits (ruling am). Both runs are archived and recorded in
`hypotheses.md`. **Next step: commit, then run sweep A a third time, then sweep B.**
From `python/`:

```
set OMP_NUM_THREADS=1
python -m experiments.n5_sweep 50 4 A
python -m experiments.n5_sweep 50 4 B
python -m experiments.n5_sweep score
```

Measured on the laptop: about 7 hours for A and 19 for B on 4
processes (missions average 190 to 233 s each). Stop and restart freely; the runner resumes. Do not score a
sweep until all of its cells are complete (H5.9, no peeking).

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

N6 is release 1.

## Then: N7, N8, N9 as the spec defines them

**N7, 6-DOF dynamics** (depends only on N1): rigid-body model with
derivatives scaled to Reaper-class mass and span, actuators with position
and rate limits and logged saturation, an inner-loop autopilot, agreement
with the 3-DOF model (turn radius and rate within 2%, fuel flow within 5%),
trim at cruise, an integrator energy check, and the emergency maneuver
funnels (each contains at least 95% of fresh Monte Carlo trajectories).
The vertical gust belongs here.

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

## Open questions carried from N5 (unchanged, now after the sweeps)

1. Balance of epistemic and pragmatic value (H5.8). After the sweeps.
2. Repeat sweeps at about 30% (H5.8c), not yet diagnosed since aj.
3. H5.6 follow-up: the price of calibration needs a wider zone and an
   any-exit measure.
4. H5.4 and H5.6 were fixture-only; generated-map versions not run.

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
  Check with `gcc --version`. On Windows, a MinGW-w64 gcc (from MSYS2 or
  conda-forge) is the usual source; untested on this machine.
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

Rulings during N5 (sec. 11): v to aj, all accepted. Summaries are in the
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
