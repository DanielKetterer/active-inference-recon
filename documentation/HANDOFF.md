# Handoff: N8, the tactical level, under way (Dec 22 2026)

Written so that a new conversation can start here. Earlier handoffs are in
git history (`b546d11`, `039b6fd`, `e93104f`).

**What defines the project.** The original spec, "Spec: Active inference for
GPS-denied reconnaissance" (Dec 18 2026), a private Claude doc of Daniel's:
https://claude.ai/artifact/L7iPUaob11u8kBNdKZxzN1. It is not in this
repository, so open it (or ask Daniel for it) before starting a milestone;
its N8 tests are copied into the checklist below. Every accepted departure
from it is a lettered ruling, a to co, in
[mathematical_model.md](mathematical_model.md) sec. 11. The spec wins unless
a ruling says otherwise.

**Where things stand.** N1 to N7 are done, on `main`, and release 1 is live
at https://danielketterer.github.io/recon/. Nothing is running and no branch
is waiting. N5 found that at mission scale the planners beat the lawnmower
safely, but valuing information and pricing risk under the covariance did not
measurably help. N8 is on branch `n8-tactical`. The shared cost table,
the 3-DOF model with height, the simulated traffic, its tracker, the tactical planner, the four agents
and the upward link are built. Rulings be to bz are made (bw a veto); ca to co are accepted.

## Start here

1. **Done: ruling bl, Dec 22.** The traffic sensor also measures an elevation
   angle with 1 deg noise (model sec. 7). Not built yet; it belongs to step
   1 of the build order.
2. **Done: branch `n8-tactical` from `main`.** Merge only when N8's five spec
   tests are answered.
3. **Done: the shared cost table** (rulings be, bm), in `config.py` and model
   sec. 9, with its switch; `tactical.climb_step` is 200 m (bh). With the
   switch on "flat", `tools/same_mission.py --prices flat` against `main`
   reports IDENTICAL for all three agents. The default is the scaled price,
   so default missions differ from N5's, as expected. The recorded N4 to N6
   runners are pinned to flat (`config.release1_config`). Do not run a new
   comparison through them.
4. **Do not re-record the page's scenes.** They are release 1's record,
   stamped with the code that flew them.
5. **Done: the 3-DOF model with height** (ruling bg). See
   `aircraft/guidance_height.py`, `tests/test_n8_height.py` and model sec. 3.5
   for the comparison with the 6-DOF model at both masses.
6. **Then pre-register N8's hypotheses** (H8.x) before any comparison run,
   and follow the build order in "Now: N8". The statistics section is at the
   end of `hypotheses.md` and is fixed (rulings bn to bp, br, bs). H8.1 to H8.7 are
   after it, **accepted by Daniel on Dec 22 2026** and fixed (H8.5
   withdrawn, cl; H8.6 on two metrics, cm).

For a Claude session in the cloud: attach the repository with push access,
then clone. Branches and `main` push from there; tags do not (they went
through Git GUI on the laptop). Playwright needs `CHROMIUM` set if no
browser is on PATH. Long sweeps run on Daniel's laptop. The site is the
separate repository `DanielKetterer.github.io`.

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
| N5 mission comparison | **done, spec test not met (recorded)** | H5.1 to H5.9 reported; H5.9: M passed, a not supported (null), b inconclusive and not supported, c not supported |
| N6 viewer and page | **done, released Dec 21** | three spec tests pass; N5 results on the page; rulings ay to bd accepted; `danielketterer.github.io/recon/` |
| N6b play mode | **retired** | not in the spec; in the commit tagged `n6-exploratory` |
| N7 6-DOF dynamics | **done, merged Dec 20 (PR #2)** | rulings an to ax; mission behaviour unchanged (same mission flown on both commits: identical) |
| N8 tactical level | **done, merged Dec 23 (PRs #3 to #5)** | Comparison scored once Dec 23: two of five spec tests **not passed** (`hypotheses.md`, "N8. Results"). Two planner defects it exposed are fixed (rulings cn, co) |
| N9 reflex level | **scored Dec 25**, write-up open (branch `n9-replay`) | 1,360 events flown on Daniel's laptop from `d5f238d`, committed as `f90abbd` before scoring, scores in `35514b3`. H9.2, H9.3, H9.4, H9.7 supported; H9.1, H9.5, H9.8 null shown; H9.6 fails as predicted. **The spec's onset test (H9.1 with H9.2) is not passed.** Scene 6 and the reflex results are on the page. Waits: the "N9. Results" section of `hypotheses.md`, the checklist below, and the ground sentence in model sec. 3.3 (6 of 100 shear flights with no reflex, and 6 with detection-only, went below ground level) |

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
- [partial] "landmark detour": 6/10 with flow, 4/10 without at gamma 64 on
  Dec 18, covariance-driven in every case. **On the current planner: 1/10
  and 3/10.** Diagnosed Dec 21: the drop comes from ruling al's revision (decide the run-out once per goto), not from ruling am. With am switched off on current main, all 20 runs make the same decisions; with only al's revision reverted, the detour is back to 5/10 and 8/10, as at the commit before it. H4.5's strict xfail is now removed (see N6 below)
- [pass (amended: b)] Nav IG is zero when w, b and k are known and fixed
- [pass] Discrete search terms match pymdp to 1e-8

### N5 (done Dec 21 2026)
- [pass] At least 50 seeds per primary cell; bootstrap CIs on paired
  differences (H5.9: 50 seeds, 12 cells, 10,000 resamples)
- [pass] Each hypothesis reported as supported, not supported, or
  inconclusive (H5.1 to H5.9, `hypotheses.md`)
- [fail (recorded)] CE mission failures rise with wind speed: no planner
  failed in any of sweep A's four wind cells (H5.9a, 0.00 [0.00, 0.00]).
  The 7 planner failures are all in sweep B, at 20 m/s, by fuel

### N6 (merged and released Dec 21 2026)
- [pass] Every number on the page traces to a replay field (and is read at
  the frame on show)
- [pass] Each scene button lands on the frame its text describes
- [pass] Works at phone width with no script errors (375 and 320 px)
- Each test catches a deliberate defect: `tools/n6_mutants.py` (29 of 29,
  two added for the N5 results section)

### N7 (merged Dec 20 2026, PR #2)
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

### N8 (scored Dec 23; the spec's wording)
- [pass; weak at 8 returns, see the 30 s diagnostic] IMM mode
  probabilities match a brute-force mode-sequence enumeration on short
  synthetic tracks (rulings i, bv): mean 0.0001, worst 0.004. On 30 s tracks
  the mean passes (0.012) and the worst does not (0.21)
- [pass] Intent information gain is zero for plans that put the intruder
  outside the field of regard
- [pass, but no-information passes too] Fixture "keep it in view": the full agent holds the intruder in
  view until intent resolves; the rule-based agent turns away blind
- [**not met**] Separation losses are lower than both tactical baselines over the
  encounter set, with confidence intervals. Lower than rule-based (+20.5
  points [13.0, 28.0]); unresolved against most-likely-intent (+5.0 [0.0,
  10.0])
- [**not met**] Cutting the upward link measurably worsens at least one mission
  metric. Targets: null shown. Losses of separation: inconclusive

### N9 (under way)
- [open] Precision trace engages and releases with no chatter
- [pass] Fixture "inferred dodge": full escapes, detection-only fires too late
  (traffic: `conflict_event(90004, 10.0)`; wind shear: `fly_approach(0, ..., strength=20)`)
- [open] Onset sweep: full at least as good at every onset time, better at short ones
- [open] Full's ROC curve dominates detection-only's over the operating range
- [open] Cutting the downward link measurably worsens false activations or late triggers
- [pass] Free-energy accounting holds for both hazard beliefs (F = surprise)

## N5: done (Dec 21)

H5.9 ran in full: sweep A (wind 0, 10, 20, 25 m/s) on its third run, after
rulings al and am stopped the first two (both archived and recorded), and
sweep B (zone 15, 20, 25 km x flow dropout 0, 20, 50%) once, 19 hours on
the laptop. 2,400 missions, scored once per sweep after it was complete.
Full text, verdicts and descriptive results: `hypotheses.md`, "N5 sweeps.
H5.9"; the short version is in the results table at the end of this file
and on the page. `python -m experiments.n5_results` recomputes everything
the page shows from the sweep file; `test_n5_results.py` checks it.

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

## N6: done (release 1, Dec 21)

Merged to main after `tools/same_mission.py` reported IDENTICAL for all
three agents, the fast suite passed, and `web/check_replay.py` passed (about
7,500 numbers traced, every button landing, 4 screen sizes). Published to
`danielketterer.github.io` under `recon/`, with a card in Selected work and
a line in the graduate-research entry. The tag `n6-exploratory` is on
GitHub and points at `b546d11` (Daniel's own tag from Dec 19, not
`9418f96` as the plan said: of the 66 files the branch retires, 65 are
identical at both commits, and the 66th, `test_play_planner.py`, differs
by 5 lines).

To publish again after a change: from `python/`, `python -m demos.demo_n6`,
then copy `python/out/n6/` over `recon/` in the site repository and push.
The page is static but must be served over HTTP.

### Rules that still hold

- The recorder is never given the agent. `sim/mission.py` calling
  `predict_to` when it logs is part of the mission's behaviour; leave it.
- A scene is recorded once. If its text stops being true of the file, the
  check fails; fix the words, not the flight. Re-record only if the
  mission code changes, and then re-register first.
- The page computes nothing about a flight or a sweep. A new number goes
  into a file the page reads, through `num()`.

### Found while building it

- **The landmark detour went away, and why.** Bisected Dec 21 over the commits since Dec 18, 20 runs each (`hypotheses.md`, "Landmark detour: what moved it"; raw rows in `results/n4_detour_bisect.jsonl`; tool `tools/detour_bisect.py`). It held at 8 to 13 of 20 through ruling al and fell to 4 of 20 at `7733a22`, which brought in ruling am and al's revision together. Switching am off changes no decision in any of the 20 runs. Reverting only al's revision (`guidance.py` and `_path.c` from `91601c6`) on current main restores 13 of 20 (5/10 and 8/10). So the cause is the revision, which changes how a goto whose target starts inside a turning circle is flown and predicted, by tens of seconds. It moves no G term directly. It moves the detour because the detour is a near-tie: when the landmark plan is not chosen it is typically within 0.07 to 0.09 nats of the best plan. The revision stays: it fixed a real flip under estimate noise. The detour is fragile emergent behaviour, and the page's scene 2 says it did not happen in that flight.
- **H4.5's strict xfail** now had its prediction met (1/10 against at most 2/10), so `-m scene` would have failed on an XPASS. Its marker is removed and the test passes on the current planner; its docstring records that it was not supported on Dec 18 (6/10) and why it passes now. H4.6 stays a strict xfail with the new count (3/10) in its reason. The pre-registered verdicts in `hypotheses.md` are unchanged. My call, not a ruling: Daniel can overrule.

## Now: N8, the tactical level

N8 is where the project's thesis gets its real test. N5 found that the
mission level's belief buys almost nothing measurable, because position
uncertainty (about 80 m) is tiny next to threats kilometres across. At the
tactical level the uncertain thing is another aircraft's intent, a few
hundred metres to a few kilometres away, against a separation of 2 km and
150 m. If belief-aware planning pays anywhere in this model, it pays here.
Pre-register N8's hypotheses so that a null is as reportable as a success.

### The rulings (Dec 21; model sec. 11, be to bk)

- **be, cost of a hazard:** P(loss) x (A + S), with A = 50 nats for the
  aircraft and S the planner's stake. Threat zones 4% per minute; loss of
  separation weighted 0.6. Both equal today's prices at S = 0. N5's flat
  prices stay behind a switch.
- **bf, traffic sensor:** the spec's, already in `config.py`: range (50 m)
  and bearing (1 deg), 10 km, +/-110 deg, 1 Hz. No range rate.
- **bg, vertical maneuvers:** the 3-DOF model plus height and climb angle,
  tested against the 6-DOF model. The mission level stays at fixed altitude.
- **bh, climb step:** 200 m, so one segment clears the 150 m separation.
- **bi, traffic density:** differs by region.
- **bj, waking:** the tactical level runs only when an intruder is inside a
  range gate.
- **bk, the encounter set:** where intent uncertainty is large next to the
  separation.
- Tactical precision stays constant (ruling h); the confidence-tracking
  version is an N9 ablation.

### To settle while building (mine to propose, Daniel's to rule)

- **Whose stake S? Ruled (bq):** each agent's own. The tactical agents share
  one mission planner, so N8's encounter comparison is not affected.
- **The range gate.** Head on at cruise, two aircraft close at about 206
  m/s: 30 s of plan plus 2 km of separation is about 8 km, against a 10 km
  sensor. The gate may turn out to be "has a track". Measure the cost per
  decision on the laptop first.
- **Climbs do not stack.** Carry `HeightState` across segments. Discard a
  branch on `InfeasibleFlight` before scoring it (model sec. 3.5).

### Before the comparison

1. **One consistency test per link between levels**, from the cost table: for
   example, the encounter cost the tactical level reports upward matches
   what it then incurs, within its own uncertainty. Every N5 defect was a
   mismatch at a boundary; this is the guard.
2. **The N8 hypotheses in `hypotheses.md`** (H8.x), with design, seeds, cells,
   traffic densities and statistics fixed before any run, in H5.9's form.

### Build order

1. **Done: traffic truth, sensor elevation, encounter set, traffic by region**
   (`world/traffic.py`, `sensors/traffic.py`; rulings bx, by).
   `TrafficField` is not wired into `fly_mission` yet: that is step 5.
2. **Done: one IMM per intruder** with association, starting and dropping
   (`estimation/traffic_imm.py`, `Tracks`). A straight intruder's intent
   almost never reaches 0.9 (model sec. 5.3), so the ruling bu scene needs a
   turning one.
3. **Done: tactical EFE** (`tactical/planner.py`; model sec. 7; rulings ca to
   cd) and **the four agents** (`tactical/agent.py`), flown by
   `sim/encounter.py`. The check owed in place of bw is done.
4. **Speed.** Measured on the cloud machine: a tactical decision takes 0.4 to
   0.9 s, on one intruder. On the final set and traffic, the pilot's timing gives
   about 42 core-hours for the scored runs, 10.4 hours on 4 processes;
   ruling bn's limit is 14. The laptop flew the 1,200 encounter runs in 24 core-hours; missions
   are not timed in the rows.
5. **Done: the upward link** (`tactical/link.py`, `sim/traffic.py`; ruling
   cg), with the consistency test and the switch that cuts it
   (`MissionTraffic(..., link=False)`).
6. **Done: the "keep it in view" fixture** (`experiments/n8_scene.py`;
   ruling cf). As asked for: an intruder whose intent
   is ambiguous, where the full tactical agent turns to keep it inside the
   field of regard until its intent resolves, and the baselines do not.
7. **Done: the pilot passes both gates** (`hypotheses.md`, "N8. Pilot log"),
   on two or three intruders at once (ck) and busier regions (cj).
   The scored runs flew on Daniel's laptop from the frozen branch
   `n8-tactical`, commit `401f1c4` (`experiments/n8_compare.py`; `run`,
   `status`, `score`).
   As asked for: the comparison (spec tests, pre-registered): losses of separation
   below both baselines, paired by seed, with bootstrap intervals; and the
   upward-link ablation (cut the link) worsening a mission metric.
8. **Done, on branch `n8-replay`: the replay.** `interface/replay_traffic.py`
   fills the `tactical` stream and adds `traffic` (the true intruders); the
   four mission recordings are untouched. Scene 5, "Keep it in view", is the
   scored fixture's seed 0, written down in `hypotheses.md` ("N8 scene 5")
   and recorded by `experiments/n8_record.py`. The page's view of it is
   `web/traffic.js`. Its text says the scene does not show the information
   term at work. `python -m demos.demo_n6 --serve` shows the page.
   Not built: a mission recording with traffic in it (the spec's inset during a
   mission; the page has no scene that needs one), and free energy for the
   traffic belief.
9. **Done Dec 23: scored and written up** (`hypotheses.md`, "N8. Results"; the
   page's second results section, from `experiments/n8_results.py`).
   `n8-tactical` is merged into `n8-replay`. All five spec tests are
   answered: three pass (tracker, information zero out of view, keep it in
   view), two do not (fewer losses than both baselines; the upward link).
   **Waits for Daniel:** the merge to `main`, then publishing the page.
10. **Done, on branch `fuel-reserve`: the fuel defect** (ruling cn;
   `tests/test_n8_reserve.py`, `tools/fuel_fix_check.py`). The five traced
   missions land and 20 calm ones are unchanged. Runners of recorded results
   stay on the old planner (`config.release1_config`, `config.n8_config`).
   H8.6 has not been flown again on the fixed planner.
11. **Done, on the same branch: Return no longer circles the base** in strong
   wind (ruling co; `tests/test_n8_return.py`). With both fixes 32 of 32
   re-flown missions return.
   **Next: N9.** Optional before or after it: H8.6 again on the repaired
   planner, on new seeds, with its own registration.

### Guards carried from N5 to N7

- Pilot a few seeds and one built hard case before any sweep, and look at
  the pictures.
- Every new test file gets a mutation script; run new tests against the
  previous commit to see them fail.
- Before merging anything that touches files a running sweep imports, fly
  one mission on both commits (`tools/same_mission.py`).
- Score once, after a sweep is complete.

## Then: N9, the reflex level

As the spec defines it: conflict and wind-shear hazard beliefs (F-factor),
precision arbitration with hysteresis (sec. 8, ruling h), the six-maneuver
repertoire on the 6-DOF model with funnel lookup (N7 built the funnels),
detected versus inferred triggers, the detection-only and no-reflex
baselines, the onset-time sweep, the ROC study, the "inferred dodge"
fixture, and the downward-link ablation. Microburst cells belong here.

Batches: (1) hazards and beliefs, **built**; (2) the controller, its look-ups, the two
baselines and the encounters, **built** (model sec. 8); (3) the links, the ROC, the scored
comparison and its hypotheses, **built and approved**; (4) scored runs, the replay's reflex stream, page scene 6, write-up.
Aircraft models are used as they are.

N9 commands, from `python/`: `python -m experiments.n9_funnels` and
`python -m experiments.n9_shear_table` rebuild the look-ups (5 minutes each);
`python -m sim.reflex_flight SEED ONSET AGENT` and `python -m sim.approach SEED AGENT`
fly one event; `python -m experiments.n9_runs pilot OUT.jsonl 2` flies the pilot.
Seeds from 90000 are pilot seeds and are never scored. The scored run,
resumable: `python -m experiments.n9_compare run 4`, then `score` once.

## Open questions

Carried from N5:

1. Balance of epistemic and pragmatic value. H5.9c asked it where denial
   is hardest and the answer was no: the information terms did not pay in
   search (wrong sign, CI spanning 0).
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
   aircraft). **Ruled Dec 21 (be).**
6. **Position uncertainty stays near 80 m** even at 50% flow dropout,
   against threats kilometres across. H5.9b came out inconclusive and not
   supported, as this predicted. Framed on the page and in the write-up as
   the reason N8 matters: intruder uncertainty is large relative to
   separation.
7. **The lawnmower rarely reaches the zone in 90 minutes** in the crossing
   family (median time in zone 0; it sweeps rows from base, as the spec
   defines it). Stated in the write-up and on the page.
8. **The Orbit primitive ends on an absolute turn sum**, so heading
   jitter can end orbits slightly early (al made the goto backstop signed;
   Orbit was left alone).
9. **The lawnmower's edge-cell sweep in 25 m/s wind took 632 s** (lane
   turns blown about at the map edge; predates al).
10. **Precision is fixed (gamma 64 with a habit prior, ruling ab).** N9's
    job is precision arbitration, so expect to revisit how it is set.

Found on Dec 21:

11. **The landmark detour depends on goto guidance.** It is a near-tie (the landmark plan is
    within about 0.1 nats of the best when not chosen), so a guidance change
    that moved no G term took it from 13/20 to 4/20. Before the page or a
    write-up leans on an emergent behaviour, check its margin, not only its
    count. A candidate N8 guard: report the G gap of every scene's key
    decision in the replay.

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
| Fast tests | `python -m pytest -q -m "not slow and not scene"` | about 4 min |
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
| N8 measurements | `python ../tools/n8_measurements.py climb` (or `stake`) | seconds (minutes) |
| N7 mutants | `python ../tools/n7_mutants.py` | about 1 min |
| N8 tracker, all numbers | `PYTHONPATH=. python tests/test_n8_imm.py` | about 1 min |
| N8 traffic figure and numbers | `python -m demos.demo_n8_traffic` | seconds |
| N8 scene, scored once Dec 22 | `python -m experiments.n8_scene` | 8 min |
| N8 tracker against near-exact, decisions | `python ../tools/n8_belief_check.py` | 3 min |
| N8 seed counts | `python ../tools/n8_power.py` | seconds |
| N8 mutants | `python ../tools/n8_mutants.py` | about 2 min |
| N5 page results | `python -m experiments.n5_results` | seconds |
| N6 page | `python -m demos.demo_n6 --serve` (writes `out/n6/`) | seconds |
| N6 page tests | `python ../web/check_replay.py` (needs Playwright) | about 3 min |
| N6 mutants | `python ../tools/n6_mutants.py` | about 10 min |
| Same mission, two checkouts | `python ../tools/same_mission.py --prices flat <other checkout> ..` | about 5 min |

Reproducing earlier stages: `hazards.pricing="flat"` (or `release1_config()`)
restores release 1's hazard prices, and everything below assumes it. `time_cost="constant"` and `commit_bonus=0`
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
| H5.9 sweep B | zone x flow dropout, 1,600 missions | scored Dec 21: H5.9-M passed; H5.9b inconclusive (+0.14 s [0.00, +0.41]), its difference in differences not supported; H5.9c not supported, both parts |
| H5.9 overall | 2,400 missions | planners beat the lawnmower in all 12 cells; the belief's value does not show at mission scale; spec's directional test not met |

Rulings during N5 (sec. 11): v to am, all accepted (ak to am on Dec 19
and 20). N7: an to ax. N6: ay to bd (Dec 21). Before N8: be to bk (Dec 21). Summaries are in the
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
