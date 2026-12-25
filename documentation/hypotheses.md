# Hypotheses (fixed before the runs they predict)

Spec rule 8: when a hypothesis fails or a scene does not happen, it is
reported plainly, and any scenario change made after seeing results is
recorded here. Each section below was committed before the code that tests
it existed. The git history is the timestamp.

---

## N4. Mission EFE (written Dec 18 2026, before any planner code)

Rulings in force: model sec. 11 r (IG_nav counts only the calibration
states w, b, k), s (Sweep search terms by Monte Carlo) and t (fixture
variants added here, before any run).

**Protocol.** Each fixture prediction is scored over 10 seeds. A seed
changes sensor noise and turbulence only; the scenario is fixed. Decisions
take the mode of the action marginal, so the policy is deterministic given
the observations. A run stops when the belief mean has spent 20 minutes
inside the jammed zone, or at 60 simulated minutes.

**Evidence available when writing these.** From the N2 filter, not the
planner: one 66 s orbit with GPS, after 5 minutes of straight GPS flight,
gains 2.98 nats on (w, b, k) when flow was also available, and 4.78 nats
without flow. A straight 66 s leg gains 0.22 nats. pref_confirm is 3 nats.

### H4.1 calibrate_edge (flow available)
The full agent selects Orbit at least once before its belief mean first
enters the jammed zone, in at least 8 of 10 seeds.
- Expected location: within the first three decisions, near the base, not
  at the zone edge. Under ruling r an orbit is worth about 3 nats wherever
  GPS is up, so nothing ties it to the edge.

### H4.2 calibrate_edge_noflow (flow dropout 0.5)
Same as H4.1, at least 8 of 10 seeds. The orbit is worth more here (about
4.8 nats), because flow and GPS together no longer pin b in straight
flight.

### H4.3 Counterfactual: calibrate_edge with the jammed zone removed
The full agent still orbits within its first three decisions, in at least 8
of 10 seeds.
- If supported, the orbit comes from the intrinsic value of calibration,
  not from the zone ahead. The page must then call scene 1 "calibrate while
  GPS is up" and must not claim the agent calibrates because of the edge.
- If not supported, the zone is what makes the orbit worth its fuel, and
  scene 1 stands as written.

### H4.4 Certainty-equivalent consequence (sec. 11 c), calibrate_edge_noflow
Paired over 10 seeds, 40 simulated minutes each. The acceptance test is
the spec's, as amended by 11 c: the certainty-equivalent agent has more
true threat exposure (seconds inside a threat zone, by truth) or a higher
P(fuel short) than the full agent.
- **Prediction: not supported on threat exposure**, because both agents
  route around the threat zone by kilometres, so exposure is likely zero
  for both. P(fuel short) is not expected to separate within 40 minutes.
- Secondary, reported either way: true position error at the end of the
  window. Predicted larger for the certainty-equivalent agent, because it
  never orbits.

### H4.5 landmark_detour (flow available)
The full agent does not select Landmark before its belief mean passes the
threat zone centre's latitude, in at least 8 of 10 seeds. With flow, the
in-zone position sigma stays at tens to hundreds of metres, far below the
5 km threat radius, so the covariance cannot make a detour pay.

### H4.6 landmark_detour_noflow (flow dropout 0.5)
The full agent selects Landmark before its belief mean passes the threat
zone centre's latitude, in at least 5 of 10 seeds. For the first decision
that selects Landmark, re-scoring every plan with C_threat evaluated at
the mean (everything else unchanged) moves the choice off Landmark.
- **Low confidence.** An early orbit with GPS (H4.1) resolves most of the
  drift before entry, so the in-zone sigma may stay too small for the
  threat term to matter even without flow.

### Fixed tolerance, stated before measuring
The planner's predicted IG_nav for an orbit with GPS, and for Landmark then
Orbit inside a zone, is within 20% of the per-update sum of a real filter
on a simulated flight of the same plan (tier 2, sec. 11 u).

### Addendum, Dec 18 2026 (after the first planner flight, before any fixture was scored)
IG_nav's summation changed from per step to net over the plan (sec. 11 r,
amended): the per-step sum kept the agent sweeping the base cell for 40
minutes on relearned random-walk drift. Under the net reading the orbit
values quoted above are almost unchanged (2.91 and 4.71 nats, from the same
N2 computation), so the predictions H4.1 to H4.6 stand as written. No
scenario was changed.

### Addendum 2, Dec 18 2026 (after the second and third planner flights, before any fixture was scored)
Two planner changes, both pending Daniel's ruling (sec. 11 v and w): the
value-to-go term, and IG_nav at a decision resolution R0. Under R0 the
orbit values quoted above become smaller once the filter is already tight,
but an orbit from the uncalibrated priors still pays several nats, so the
predictions stand. No scenario was changed.

### Results, Dec 18 2026 (10 seeds per case; `documentation/results/n4_scenes.jsonl`)

| | Prediction | Result | Verdict |
|---|---|---|---|
| H4.1 | Orbit before entry, >= 8/10 | 0/10 | **not supported** |
| H4.2 | Orbit before entry, >= 8/10 | 0/10 | **not supported** |
| H4.3 | Orbit in the first 3 decisions with no zone, >= 8/10 | 0/10 | **not supported as worded**; its question is answered (below) |
| H4.4 | CE more threat or P(fuel short): predicted not supported | both 0 for both agents | **not supported, as predicted** |
| H4.4 secondary | CE larger true position error | higher in 9/10, +43 m mean (full 0 to 55 m, CE 3 to 151 m) | **supported** |
| H4.5 | No Landmark before the threat, with flow, <= 2/10 | 0/10 | **supported** |
| H4.6 | Landmark before the threat without flow, >= 5/10 (low confidence) | 0/10 | **not supported** |

What the agent did instead, from the same runs:
- **It calibrates at base by sweeping, not by orbiting.** The first action
  is Sweep in all 30 runs of H4.1 to H4.3. A Sweep's turns with GPS
  calibrate (w, b, k) and search at the same time. The behaviour is the
  same with no zone (H4.3), so the early calibration is intrinsic: nothing
  ties it to the edge. Scene 1 as written ("an orbit at the edge") does not
  happen in these fixtures.
- **It orbits inside the zone, after a Landmark.** Landmark then Orbit
  appears in 7/10 runs with flow and 9/10 without, never in the no-zone
  counterfactual, and the certainty-equivalent agent takes no Landmark in
  any run. That is the in-zone heading-calibration sequence of model sec.
  4.3, found by the planner without a rule.
- **The threat term never engages in these fixtures.** No decision comes
  within 4.5 km of a threat edge, and in-zone position sigma stays at or
  under 61 m (132 m for the certainty-equivalent agent). The landmark
  detour scene needs a belief of kilometres near a threat; neither fixture
  produces one, with or without flow.

No scenario has been changed in response. A fixture that would produce
the detour scene is a new hypothesis for N5, to be written down before it
is run.



### Results re-run at gamma 64 (sec. 11 ab), Dec 18 2026 (10 seeds per case; `documentation/results/n4_scenes.jsonl`; the gamma-4 results are kept in `n4_scenes_gamma4.jsonl`)

Same protocol, same seeds, defaults after rulings v to ab (z, aa, gamma 64,
commit_bonus 6.4).

| Case | gamma 4 | gamma 64 |
|---|---|---|
| H4.1 orbit before entry (predicted >= 8/10) | 0/10 | 0/10 |
| H4.2 same, no flow (>= 8/10) | 0/10 | 0/10 |
| H4.3 orbit in first 3 decisions, no zone (>= 8/10) | 0/10 | 0/10 |
| H4.4 CE more threat or fuel risk | no (both 0); CE position error higher 9/10, +43 m | no (both 0); CE higher 8/10, +15 m |
| H4.5 Landmark before the threat, flow (<= 2/10) | 0/10, supported | **6/10, not supported** |
| H4.6 same, no flow (>= 5/10; detour from the covariance) | 0/10 | 4/10; covariance-driven in 4/4 |
| Landmark then Orbit inside the zone (H4.1, H4.2, H4.4 full) | 7/10, 9/10, 9/10 | 0/10, 0/10, 0/10 |
| Any Orbit at all (H4.1, H4.2) | 7/10, 9/10 | 0/10, 0/10 |
| Median probability of the chosen action | 0.11 to 0.12 | 0.99 to 1.00 |
| Mean decision time | 2.6 to 3.1 s | 1.7 to 2.2 s |

Reading:
- The in-zone Landmark-then-Orbit that N4 reported as emergent behavior
  was produced by the flat action marginal. Under averaging over
  continuations, Orbit was a first step that kept many good options open;
  it was rarely the first step of the best plan. At gamma 64 the agent
  never orbits.
- The landmark-detour scene now happens, in 10 of 20 runs, and in every one
  re-scoring with the threat term at the mean moves the choice off
  Landmark: the covariance drives it. N4 could not stage this scene. It
  happens more often with flow (6/10) than without (4/10), the opposite of
  the predicted direction. With 10 seeds the difference is not
  distinguishable from noise.
- Threat dwell stays 0 in every run of both regimes.
- H4.5 was the only supported N4 prediction; it is now a strict xfail.

---

## N5. Notes toward the hypotheses (Dec 18 2026, before any N5 run; not yet hypotheses)

Confounds to design around or state, found while building z and aa:

1. **V_togo ignores threats in transit** (sec. 11 v). It pulls every agent
   toward cells behind threat zones, and only the 3-primitive horizon
   routes around them. Differences in threat exposure between agents may
   be partly V_togo.
2. **Baselines see almost no value on generated maps** (milestone notes,
   "Before N5", 3). Goal-only and certainty-equivalent value only
   confirmations, and their 100th-best cell is worth 0.
3. **Precision** (sec. 11 ab, ruled: gamma 64, commit_bonus 6.4). Every
   agent gets the same gamma and the same habit prior.
6. **The N4 scene results were taken at gamma 4.** Re-run at gamma 64 (see
   the N4 section's second results table): the in-zone orbit is gone and the
   landmark detour now appears. N5 hypotheses build on the gamma-64 table.
4. **Fixture priors have two values**, so the fuel shadow price cannot move
   there. Scene 4 needs a graded prior.
5. A fixture that actually stages the landmark-detour scene (from N4) is
   still owed.


---

## N5. Mission comparison (written Dec 18 2026, before any N5 run)

Defaults: rulings v to af (z, aa, gamma 64, commit_bonus 6.4, U_detect for
every agent). Decisions sample from the action marginal, as N5 is specified.
Seeds change sensor noise and turbulence only. 10 seeds per case unless
stated. Outcomes come from the truth log (threat dwell is true time inside a
threat zone), never from the agent's belief.

### H5.1 threat_drift: ignoring the covariance costs threat exposure
- The certainty-equivalent agent logs threat dwell > 0 in **>= 6/10**
  seeds.
- The full agent logs threat dwell = 0 in **>= 8/10** seeds.
- Paired by seed, CE minus full dwell is positive on average.

### H5.2 threat_drift: how the full agent avoids it
The full agent either takes a Landmark fix before passing the threat (y <
26 km), or keeps its believed track at least 1.5 km from the threat edge,
in **>= 8/10** seeds. Where it takes the Landmark, re-scoring that decision
with the threat term at the mean moves the choice off Landmark in **all**
cases (the covariance drives it, as in H4.6).

### H5.3 threat_drift_mirror: the control
- Both agents log threat dwell = 0 in **>= 8/10** seeds.
- If H5.1 holds and H5.3 fails, the exposure in H5.1 is not the drift, and
  H5.1 does not show what it claims.

### H5.4 headwind_fuel_graded: the shadow price moves; no fuel failure (a stated null)
- For the full agent, the logged fuel shadow price at the last decision
  before Return is **>= 1.5x** its value at launch in **>= 8/10** seeds.
- Both agents land with fuel above the reserve in **10/10**. I predict no
  fuel difference between them: outside the zone GPS fixes the wind, so
  the certainty-equivalent agent's return estimate is as good as the full
  agent's. If CE runs short, this prediction fails, and that is a finding.

### H5.5 generated maps (agents, seeds and winds fixed after profiling, before any run)
- Metrics: true targets detected, expected mass found per kg of fuel,
  threat dwell, true position error at the end.
- Direction predicted now:
  - full >= goal-only in mass found per kg (information gain should buy
    better-aimed sweeps);
  - CE has the most threat dwell.
- The lawnmower baseline must be built first.
- The seed count and the grid are written here before the first run.


### Results H5.1 to H5.3 (Dec 18 2026; `documentation/results/n5_scenes.jsonl`; 40 runs, decisions sampled)

| Case | Threat dwell > 0 | Mean dwell | Median closest truth to threat edge | Landmark before y = 26 km |
|---|---|---|---|---|
| threat_drift, full | 0/10 | 0 s | +2136 m | 10/10 |
| threat_drift, CE | **6/10** | 38 s | -727 m | 3/10 |
| mirror, full | 0/10 | 0 s | +616 m | 10/10 |
| mirror, CE | 0/10 | 0 s | +772 m | 2/10 |

- **H5.1 supported** (6/10 against >= 6/10; full 10/10 against >= 8/10).
- **H5.3 supported** (both 10/10): the exposure is the drift.
- **H5.2 supported in its first clause** (10/10), **not in its second**
  (0/10). The full agent's Landmark comes near base, with the threat beyond
  the 3-primitive horizon, so C_threat is about 0 at that decision and
  IG_nav drives it. It does the same in the mirror, where the threat does
  not matter.
- **How the full agent avoids the threat** (10/10 in both variants):
  1. one Sweep at base;
  2. it leaves the jammed zone 1 km south, where GPS works;
  3. it orbits there until sigma is about 2 m;
  4. it takes the Landmark fix;
  5. then it flies north.
  The certainty-equivalent agent, which has no IG_nav, flies straight north.
- **Scene 1 occurred here.** Calibrating at the zone's edge before entering
  happened in every full-agent run. The fixture's southern edge was set
  1 km from base without intending a GPS exit; the agent found it. Scene 1
  was cut this morning (sec. 11 ac) on the grounds that turns with GPS
  calibrate first. Here the base had no GPS, so the agent went and got it,
  which is consistent with that reasoning. Whether this reinstates scene 1
  is Daniel's ruling.
- What H5.1 shows is that epistemic value (IG_nav) keeps the full agent out
  of the threat. It does not show risk-sensitive routing under
  uncertainty: the covariance term never had the chance. That claim rests
  on the gamma-64 H4.5 and H4.6 detours.

### Results H5.4 (Dec 18 2026; `documentation/results/n5_headwind.jsonl`; 20 full missions, decisions sampled)

- **Supported.** The full agent's fuel shadow price at the Return decision
  is >= 1.5x its launch value in **10/10** runs (median 9.4x; the CE
  agent's own price, 19.3x).
- **The stated null holds.** Both agents land above the reserve in 10/10,
  2 to 7 kg above a 71 kg reserve. Paired by seed, the certainty-equivalent
  agent lands with 0.2 kg more fuel on average (less in 5/10). Both turn
  home at 5.13 to 5.17 h in every run.
- Neither agent entered a threat. Seed 0 ran on the numpy code and seeds 1
  to 9 on the C ports (identical to rounding).

### H5.5 grid, fixed Dec 18 2026 before any H5.5 run

- **Scenarios:** generated seeds 0 to 19, wind as drawn (0 to 25 m/s).
- **Agents:** full, goal-only, certainty-equivalent, lawnmower; the same
  20 scenarios for each (paired).
- **Runs:** full missions to landing, decisions sampled. 60 planning
  missions at about 6 core-minutes each, about 6 core-hours; the
  lawnmower is nearly free.
- **Primary metric:** true targets detected, i.e. targets that produced at
  least one true camera detection.
- **Secondary metrics:** true targets detected per 100 kg of fuel, threat
  dwell, true position error at landing, fuel left at landing.
- **H5.5a:** full >= goal-only in true targets detected in >= 12/20 paired
  scenarios.
- **H5.5b:** the certainty-equivalent agent's total threat dwell over the
  20 exceeds the full agent's, and it is > 0 in more scenarios.
- **H5.5c:** each planning agent detects more true targets than the
  lawnmower in >= 14/20 paired scenarios.


### Results H5.5 (Dec 18 2026; `documentation/results/n5_grid.jsonl`; 80 full missions after ruling ag)

The first 57 runs before ag are kept as `n5_grid_invalid_early_return.jsonl`.

| Agent | True targets detected (of 119) | Threat dwell total | > 0 in | Landing error median |
|---|---|---|---|---|
| lawnmower | 17 | 7515 s | 9/20 | 2 m |
| full | 15 | 250 s | 1/20 | 2 m |
| goal-only | 17 | 145 s | 2/20 | 2 m |
| CE | 16 | 303 s | 3/20 | 3 m |

- **H5.5a met as written (17/20), but it says nothing:** 16 of 20 pairs tie;
  full beat goal-only once and lost three times.
- **H5.5b met as written** (CE 303 s against full 250 s; > 0 in 3 against
  1), on numbers too small to carry it.
- **H5.5c not supported:** full beat the lawnmower in 5/20, goal-only in
  7/20, CE in 6/20, against >= 14/20.
- **The planners' one clear win is safety:** 145 to 303 s of threat dwell
  against the lawnmower's 7515 s.

**The prior was worth exploiting; the planners did not.** The 90
highest-prior cells hold 59 of the 119 targets; the lawnmower's first 90
cells hold 23 (random: 27). Two failures, from flying seeds 1 and 3 again
with logging:
1. **Re-sweeping:** seed 1, full agent, 50 sweeps of only 14 distinct
   cells (goal-only: 11). It picks high-prior cells (median prior rank
   20, against the lawnmower's 178), then sweeps them 3 to 4 times. After
   a miss a cell's value does not fall below the cost of flying to a fresh
   one.
2. **Wandering:** seed 3, full agent, 5 sweeps in the whole mission and
   about 5 h of transits in every direction near base. Every top plan is
   pure transit with V_togo flat at about 0.24 and no sweep. V_togo
   credits a plan the best reachable cell's value wherever the plan ends,
   and the trip is charged at a rate (about 0.03 nats/min) too small to
   reward getting closer. Nothing pulls the agent to the cell, so it
   drifts. This is a defect of sec. 11 v (accepted) as it combines with z.

N5's headline comparison is not meaningful until the search layer is
fixed. Both failures are recorded, not tuned (rule 8).


### H5.6 scene 1 reinstated as a new hypothesis (written Dec 18 2026, before any run)

Scene 1 was cut (sec. 11 ac), then appeared unpredicted in threat_drift:
the full agent stepped out of the zone to calibrate on GPS in 20/20 runs.
An observation found that way does not count as a confirmation, so it is
tested here on fresh fixtures (`denied_launch_1`, `_3`, `_5`, `_8`):
- the base is inside a jammed zone whose GPS edge is d km south;
- the hot cells are north, beyond the zone;
- there is no threat and no landmark near the route.

So the only reason to step out is calibration, and the detour is about 2d
km. 10 seeds per distance per agent, decisions sampled, defaults after
rulings v to ag.

**Measured:** the agent "steps out" if its true track leaves the zone
southward before first reaching 5 km north of base.

Predictions:
- **H5.6a:** the full agent steps out at 1 km in **>= 8/10** and at 3 km
  in **>= 5/10**.
- **H5.6b:** the full agent's step-out count does not increase with
  distance, and is **<= 2/10** at 8 km: past some distance the detour
  costs more than the drift it prevents.
- **H5.6c:** the certainty-equivalent agent steps out in **<= 1/10** at
  every distance.

The distance where the full agent stops stepping out is reported as the
agent's price of calibration, not predicted beyond H5.6a and b.


### Results H5.6 (Dec 18 2026; `documentation/results/n5_denied.jsonl`; 80 runs)

| GPS edge south | full: stepped out south | full: left the zone in any direction (checked after) | CE: stepped out |
|---|---|---|---|
| 1 km | 10/10 | 10/10 | 0/10 |
| 3 km | 10/10 | 10/10 | 0/10 |
| 5 km | 10/10 | 10/10, all south | 0/10 |
| 8 km | 0/10 | **10/10, east or west** | 0/10 |

- **H5.6a supported** (10/10 at 1 and 3 km).
- **H5.6c supported** (0/10 at every distance).
- **H5.6b met as written, not in substance.** At 8 km the full agent did not
  stop stepping out. After a first move northeast or northwest, the
  zone's side edge (12 km from base) became the nearest, and it exited
  there and calibrated to 1.8 m sigma in 10/10. The pre-registered measure
  watched only the south edge. That is a flaw in my measure and fixture,
  not a finding about the agent, and no cutoff was found within the range
  tested.
- **How it calibrates:** with a Sweep outside the zone (turns under GPS)
  in most runs, not an Orbit. Position sigma reaches 1.8 to 1.9 m before
  it heads north.
- **Follow-up, not yet pre-registered:** to find the price of calibration,
  the zone must be wide enough that the south edge is always the nearest
  GPS, and step-out must be measured in any direction.


### H5.7 the H5.5 comparison re-run (written Dec 18 2026, before any run; runs after ai is ruled)

The same 20 generated scenarios, the same 4 agents, full missions, decisions
sampled, after rulings ah and ai (`python -m experiments.n5_grid`, writing a
new results file; H5.5's file is kept). Same metrics as H5.5. Predictions:
- **H5.7a:** the full agent detects more true targets than the lawnmower
  in **>= 12/20** paired scenarios, and in total. The prior puts 59 of 119
  targets in its top 90 cells; an agent that sweeps distinct high-prior
  cells should beat an order that ignores the prior.
- **H5.7b:** goal-only also beats the lawnmower in **>= 12/20**.
- **H5.7c:** the full agent sweeps distinct cells: repeat sweeps are **<=
  20%** of its sweeps, pooled over the 20.
- **H5.7d:** the planners' threat dwell stays below the lawnmower's in total
  (the one H5.5 result that held).

No prediction between full and goal-only: H5.5 gave no basis for one.


### Results H5.7 (Dec 19 2026; `documentation/results/n5_grid_h57.jsonl`, 80 missions; sweep logs from re-flown full missions in `n5_h57_full_sweeps.jsonl`, which reproduce the grid exactly)

| Agent | True targets (of 119) | W/T/L against the lawnmower | Threat dwell total | > 0 in |
|---|---|---|---|---|
| lawnmower | 17 | | 7515 s | 9/20 |
| full | 21 | 8/9/3 (sign test p = 0.11) | 787 s | 7/20 |
| goal-only | 22 | 7/10/3 (p = 0.17) | 256 s | 3/20 |
| CE | 23 | 9/7/4 (p = 0.13) | 132 s | 3/20 |

- **H5.7a not supported:** full beat the lawnmower in 8/20 (>= 12/20
  predicted), though more in total (21 against 17).
- **H5.7b not supported:** goal-only 7/20.
- **H5.7c not supported:** **57% of the full agent's sweeps were repeats**
  (632 of 1113; <= 20% predicted). The share grows through the mission:
  19%, 53%, 77%, 79% by quarter of its sweeps. On seed 17 it swept one cell
  41 times and its neighbour 29.
- **H5.7d supported:** every planner's total dwell is below the
  lawnmower's.
- Ties are common because the lawnmower finds nothing in 10 of the 20
  scenarios and the planners often find one target. All planners
  improved on H5.5 (15 to 17 targets, now 21 to 23).
- The full agent's dwell is mostly one run (seed 12, 599 s).

**Diagnosis (sec. 11 aj, proposed):** U_detect (ad) rewards the
probability mass a sweep finds, without excluding mass already found. In 15
of 20 runs the full agent's most-swept cell is the neighbour of a true
target's cell. A sweep of the neighbour catches the target with the swath's
edge, a true detection raises the map there, and every re-sweep is paid
about 0.85 x 3 nats again for re-finding it, so the loop does not end.
Seed 12's dwell is the same magnet beside a threat. The fixtures and the
2-hour checks did not show it, because it starts after the first detection
and grows from there.


### H5.8 the comparison re-run after aj (written Dec 19 2026, before any run)

The same 20 generated scenarios and 4 agents, full missions, decisions
sampled, after ruling aj (U_detect counts only undetected mass). Results go
to `n5_grid_h58.jsonl`, and the full agent's sweeps are logged in the same
runs. H5.7's thresholds are kept, so the bar does not move after seeing
H5.7:
- **H5.8a:** full detects more true targets than the lawnmower in
  **>= 12/20** paired scenarios, and in total.
- **H5.8b:** goal-only does the same in **>= 12/20**.
- **H5.8c:** repeat sweeps are **<= 20%** of the full agent's sweeps,
  pooled.
- **H5.8d:** every planner's total threat dwell is below the lawnmower's.


### Results H5.8 (Dec 19 2026; `documentation/results/n5_grid_h58.jsonl`; 80 full missions, sweeps logged in the same runs)

| Agent | True targets (of 119) | W/T/L against the lawnmower | Sign test (one-sided) | Threat dwell total | Repeat sweeps |
|---|---|---|---|---|---|
| lawnmower | 17 | | | 7515 s (9/20) | |
| full | 30 | 12/4/4 | p = 0.038 | 330 s (5/20) | 30% |
| goal-only | **39** | 14/4/2 | p = 0.002 | 215 s (6/20) | 30% |
| CE | 38 | 12/6/2 | p = 0.007 | 96 s (4/20) | 28% |

- **H5.8a supported:** 12/20, at the threshold, and 30 against 17 in total.
- **H5.8b supported:** 14/20.
- **H5.8c not supported:** 30% repeats against <= 20%. This is down from
  57% in H5.7.
- **H5.8d supported:** every planner's dwell is far below the
  lawnmower's.
- **Not predicted, and the most important result of N5:** the full agent
  finds *fewer* targets than the agents without information terms.
  Goal-only beat it in 7 scenarios and lost in 3 (p = 0.17); CE beat it in
  8 and lost in 3 (p = 0.11). In total: full 30, goal-only 39, CE 38. It
  also has the most threat dwell of the three planners.
  - On this metric, information-seeking costs target finding: what the
    full agent spends on IG_nav and IG_search does not come back as
    detections.
  - H5.1 and H5.6 show where epistemic value pays: calibrating before a
    GPS-denied leg kept the full agent out of a threat the
    certainty-equivalent agent drifted into.
  - The comparison is about the balance of preferences
    (pref_detect = 3 against the information terms at weight 1), and it is
    for Daniel to weigh before release 1.
- With 20 scenarios the differences among the three planners are not
  significant; their advantage over the lawnmower is.


---

## N5 sweeps. H5.9 (written Dec 19 2026, before any sweep run)

The spec's N5 sweeps, under ruling ak (`mathematical_model.md` sec. 11):
90-minute missions on `generate_crossing` (layout `inside`: one jammed
zone two cells from the base with the intel inside it, threats on or
beyond its edge). Runner: `experiments/n5_sweep.py`; results to
`documentation/results/n5_sweep_h59.jsonl`.

### Design, fixed now

- **Agents:** full, goal-only, certainty-equivalent (CE), lawnmower. Same
  seeds in every cell (paired). Decisions sampled from the action marginal.
- **Seeds:** 0 to 49 in every cell (spec: at least 50).
- **Sweep A (wind):** 0, 10, 20, 25 m/s; medium zone (20 km); flow
  dropout 20%.
- **Sweep B (denial):** zone 15, 20, 25 km x flow dropout 0, 20%, 50%;
  wind 20 m/s. B's (20 km, 20%) cell is A's 20 m/s cell, flown once.
  12 cells in all; A is flown first.
- **Failure:** the mission does not end in Return (fuel exhausted or
  time cap), or true threat dwell exceeds `threat_dwell_limit` (300 s).
- **Outcomes come from truth:** targets detected (at least one true
  camera detection), confirmed cells (posterior >= 0.95) split into true
  and false, threat dwell, fuel margin at landing (fuel left minus the
  reserve), share of flight time inside the jammed zone.
- **Statistics:** per agent and cell, medians and the worst decile (10th
  percentile of targets, 90th of dwell). For comparisons, paired
  differences by seed, mean with a percentile bootstrap 95% interval
  (10,000 resamples, `config.sim.bootstrap`). "Supported" means the
  interval excludes 0 in the predicted direction; "not supported" means it
  excludes 0 the other way or the point estimate has the wrong sign;
  otherwise "inconclusive". No correction for multiple comparisons: the
  primary hypotheses are H5.9a to c, and everything else is reported as
  description.
- **No peeking:** results are scored once per sweep, after all of its
  cells are complete. A run stopped early is reported with its n.

### H5.9-M manipulation check (gates every hypothesis in a cell)

The full agent's median share of flight time inside the jammed zone is
at least 5% (`sweep.min_zone_share`) in every cell. A cell that fails is
reported as not testing its question, and its hypotheses as
inconclusive. (Pilot, seeds 1000 to 1003 at 20 m/s and 20%: 31.5%, 45.3%,
66.7% for 15, 20, 25 km.)

### H5.9a CE mission failures rise with wind (the spec's N5 test)

In sweep A, CE's failure indicator at 25 m/s minus at 0 m/s, paired by
seed, is positive. The same quantity is reported for full and goal-only.
My expectation, stated so it can be wrong: this may come out
inconclusive. No mission failed in H5.1 to H5.8, and every agent prices
fuel. A wind-driven failure needs the headwind to arrive while the agent
is deep inside the zone, where CE has no wind estimate it doubts.

### H5.9b uncertainty in the risk terms buys safety when denial is hard

- In sweep B's hardest cell (25 km, 50%), CE's threat dwell minus
  goal-only's, paired, is positive.
- Difference in differences on the medium zone: (CE - goal-only dwell at
  50% dropout) minus (the same at 0%), bootstrapped over seeds, is
  positive.

Goal-only and CE differ only in whether risk is evaluated under the
covariance, so this isolates the instrumental value of the belief.

### H5.9c the epistemic terms pay in search when denial is hard

- In the hardest cell (25 km, 50%), full's targets detected minus
  goal-only's, paired, is positive.
- Difference in differences: (full - goal-only targets) in the hardest
  cell minus the same in the easiest cell (15 km, 0%), bootstrapped over
  seeds, is positive.

This is H5.8's open question asked where the thesis says it should
reverse. H5.8 found full behind goal-only on the plain generator. If c
fails here too, the direct information terms do not pay for themselves in
search under this model, and that is the result.

### Descriptive (reported, not hypotheses)

- Every planner against the lawnmower, per cell.
- False confirmations by agent and cell (search attributed through a wide
  belief should smear; the spec's "poor navigation directly degrades
  search").
- Fuel margin and the worst decile of every metric.
- Zone share for every agent, not only full.
- Sensor-error sweep (0.5x, 1x, 2x): not in H5.9; run later if compute
  allows.

### Compute

About 75 to 130 s of wall time per planning mission on one core (pilot),
so about 1.6 core-minutes. Sweep A: 4 cells x 50 seeds x 3 planners,
about 16 core-hours. Sweep B adds 8 cells, about 32 core-hours. The
lawnmower is nearly free. The runner resumes from its JSONL.

### Sweep A, first run (Dec 20 2026): scored, then superseded by ruling al

Scored as pre-registered, 50 seeds x 4 cells x 4 agents, complete.

- **H5.9-M: passed** in every cell (full agent's median time in zone
  57.6%, 52.5%, 51.5%, 53.6% at 0, 10, 20, 25 m/s).
- **H5.9a: not supported, opposite direction.** CE failures 4 at 0 m/s
  and 0 at 25 m/s; paired difference (25 minus 0) -0.08, 95% CI [-0.16,
  -0.02]. Goal-only the same; full 3 to 1, CI spans 0.
- **Cause:** every planner failure at 0 m/s, and 9 of the lawnmower's 25,
  was fuel exhaustion while orbiting a target that goto guidance could
  not reach in still air (ruling al). The failure count measured a
  guidance defect, not the agents' wind handling.

**Amendment, written before any rerun:** sweep A is rerun in full under
ruling al, with the same design, seeds and hypotheses, and the rerun is
H5.9's result. The first run stays on record at
`documentation/results/n5_sweep_h59_run1_pre_al.jsonl`. Its other
comparisons were seen when scoring; none of them changed the design,
which is unchanged from the pre-registration above. Sweep B had not
started.

### Sweep A, second run (Dec 20 2026): stopped, not scored

Started under ruling al at 05:00. At 07:30, after 239 of 800 missions
(cells 0 m/s complete, 10 m/s at 39), it was stopped because a pilot
seed (1000, outside the sweep) showed the stake defect of ruling am,
which affects every planning agent's late-mission behaviour and so H5.9a.
The partial results were counted, not scored, and are archived at
`documentation/results/n5_sweep_h59_run2_partial_pre_am.jsonl`.

**Amendment, written before the third run:** sweep A is run again in full
under rulings al (as revised Dec 20) and am, same design, seeds and
hypotheses; that run is H5.9's result. Before it, pilot seed 1001 was
flown at 0 and 25 m/s with all four agents (outside the sweep) to look
for further defects; it found the al revision and nothing else.

### Sweep A, third run (Dec 20 2026): H5.9's result for sweep A

Run under rulings al (revised) and am, same design, seeds and hypotheses.
Complete: 800 missions, 50 seeds x 4 cells x 4 agents, no duplicates.
Results: `documentation/results/n5_sweep_h59.jsonl` (on the laptop it was
written as `n5_sweep_h59.local_copy.jsonl`; renamed when committed, content
unchanged). Scored by `python -m experiments.n5_sweep score`; H5.9-M and
H5.9a by hand as in the first run.

- **H5.9-M: passed** in every cell (full agent's median time in zone
  55.8%, 58.8%, 57.8%, 54.9% at 0, 10, 20, 25 m/s).
- **H5.9a: not supported, null.** No planning agent failed a mission in
  any wind cell: CE 0 of 50 at 0 m/s and 0 of 50 at 25 m/s, paired
  difference 0.00, 95% CI [0.00, 0.00]; goal-only and full the same. This
  is the outcome my expectation above named: every agent prices fuel, and
  in this family no headwind caught one deep in the zone without margin.
  The spec's N5 test ("CE fails more often in high wind") is therefore not
  met in sweep A. Fuel margins were thin but positive (full agent median
  0.5 to 0.8 kg).

Descriptive (not hypotheses):

- All 72 failures are the lawnmower's (17, 19, 18, 18 by wind): 70 by
  threat dwell over the 300 s limit, 2 by fuel exhaustion. Its 25 minus
  0 m/s failure difference is +0.02, CI [-0.04, +0.10].
- Threat dwell: the full agent dwelt longer than CE in every wind cell
  (paired mean +10 to +15 s, CIs above 0), and longer than goal-only at
  10 and 20 m/s (+13 s; CIs above 0). Medians are 0 to 1 s for all three;
  the difference sits in the tails (worst decile about 43 s for full, 16
  to 20 s for CE). Every value is far under the 300 s limit. This bears on
  H5.9b's direction only as a caution: H5.9b compares CE with goal-only in
  sweep B, which has not run.
- Targets detected: no planner difference with a CI excluding 0 (full
  minus CE +0.2 at 20 m/s, CI [-0.04, +0.42]). False confirmations 3 to 9
  per agent and cell, highest at 20 m/s.

### Sweep B (Dec 20 to 21 2026): H5.9's result for sweep B

Run on the laptop from the commit sweep A's third run used, same design,
seeds and hypotheses. Complete: 1,600 missions (8 cells x 50 seeds x 4
agents; the (20 km, 20%) cell is sweep A's 20 m/s cell). With A, the file
holds 2,400 missions, 200 in each of the 12 cells, no duplicates.
Committed Dec 21 (`56bdcab`). Scored once, after it was complete, by
`python -m experiments.n5_sweep score`; the numbers the page shows are
recomputed by `python -m experiments.n5_results` into
`web/replays/n5_results.json`, which a test checks against the sweep file.

- **H5.9-M: passed** in every B cell (full agent's median time in zone:
  15 km 35.5%, 36.3%, 40.2%; 20 km 53.6%, 57.8%, 57.3%; 25 km 65.0%,
  60.3%, 65.6%, at 0, 20 and 50% dropout).
- **H5.9b, hardest cell (25 km, 50%): inconclusive.** CE minus goal-only
  threat dwell +0.14 s, 95% CI [+0.00, +0.41]: the right sign, but the
  interval touches 0. Most seeds have no dwell for either agent.
- **H5.9b, difference in differences (20 km, 50% minus 0%): not
  supported.** -1.38 s, CI [-7.04, +3.82]: wrong sign.
- **H5.9c, hardest cell: not supported.** Full minus goal-only targets
  -0.14, CI [-0.34, +0.04]: wrong sign.
- **H5.9c, difference in differences (hardest minus easiest): not
  supported.** -0.18, CI [-0.46, +0.12]: wrong sign.

Descriptive (not hypotheses):

- Planners against the lawnmower: the full agent found more targets in
  every one of the 12 cells (+0.52 to +1.20 per map, CIs above 0). The
  lawnmower failed 14 to 20 times per cell, almost all by threat dwell,
  and its median time in the jammed zone is 0: it sweeps outward from the
  base and rarely gets there in 90 minutes (open question 7).
- Planner failures were rare, all fuel exhaustion: full 1 (15 km, 0%) and
  1 (15 km, 50%), goal-only 2 (15 km, 0%) and 1 (20 km, 0%), CE 1 (15 km,
  0%) and 1 (20 km, 0%). Over all 12 cells: full 2, goal-only 3, CE 2 of
  600 each. They fall on five different seeds (4, 7, 8, 10, 45). (Corrected
  Dec 21: this first read the shared minimum fuel margin, -16.25 kg, as one
  hard seed. It is the reserve itself: any aircraft that runs dry ends
  16.25 kg below it.)
- Threat dwell: the full agent dwelt longer than CE in every B cell (+3.6
  to +25 s, CIs above 0), and longer than goal-only in every cell but
  (25 km, 0%) (+1.1 s, CI [-10.7, +8.7]). Over all 12 cells, full minus
  CE +12.5 s per mission, CI [+10.1, +15.2]; full minus goal-only +10.8,
  CI [+8.0, +13.7]. The worst decile is 54 s for full, 25 for goal-only,
  22 for CE, against the 300 s limit; the longest single mission was 288 s
  (full).
- Targets over all 12 cells: full minus CE +0.08, CI [+0.01, +0.14]; full
  minus goal-only +0.05, CI [-0.01, +0.11].
- False confirmations: 1 to 11 per agent and cell, with no steady trend
  in denial for any agent. The one sharp gap is the hardest cell, where
  the full agent has 8 against 2 for goal-only and 2 for CE.

**What H5.9 says, A and B together.** The planners beat the lawnmower,
safely. Neither the information terms (H5.9c) nor the covariance in the
risk terms (H5.9b) measurably helped where denial was hardest, and CE did
not fail more in wind (H5.9a). The spec's N5 tests are run and reported;
the one with a stated direction ("CE fails more often in high wind") is not
met. The full agent's extra time under threat is the clearest difference
between the planners, and it is the opposite of what an agent that values
its own uncertainty was expected to do near a threat. Goal-only pays the
same threat price and dwells less, so the information terms cause it, not
the price alone. The likely reason the belief buys so little is
scale (open question 6): the position sigma stays near 80 m against zones
kilometres across. The tactical level, where an intruder's intent is
uncertain at a few hundred metres, is where the same machinery should
matter, and N8 is built to test that.

---

## N6 scenes (written Dec 20 2026, before any recording)

The page replays four fixtures. Each is flown **once**, seed 0, by the full
agent and the certainty-equivalent agent (CE), on the mission planner N5
measures, and what happens is what the page shows. If a scene's event does
not happen, its button lands on the fallback frame below and the text says
so. No fixture, seed or predicate changes after the recording. Code:
`python/experiments/n6_scenes.py` (`find` picks the frame, `holds` checks
it, written separately).

**What was already known when this was written.** Seed 0 is the first seed
of each protocol and was not picked by outcome, but its outcome under
earlier code is in the archives for scenes 1, 2 and 4: denied_launch_3 seed
0 stepped out (full) and did not (CE); landmark_detour seed 0 took the
Landmark; headwind_fuel_graded seed 0 landed above the reserve (both).
Rulings ah to am came after some of those runs, so they predict but do not
settle the recordings. Scene 3 has never been flown by this planner (only
by the retired teaching planner, whose recording was not consulted).
These are illustrations with one seed each. How often a behaviour occurs is
N5's question, not the page's.

A frame is a time on the replay's clock. "Decision at t" is the last
decision made at or before t.

### Scene 1. Calibrate at the edge (`denied_launch_3`, decisions sampled)
Ends when the truth is 15 km north of base (as in H5.6). The orbit before
entry that the spec describes never occurred (H4.1, H4.2: 0/10), so the
scene shows H5.6's form: launched inside the jammed zone, does the agent
go out to get GPS before it commits north?
- **Event and button frame (`step_out`, full):** the first truth sample
  with GPS available, if it comes before the truth is first 5 km north of
  base. Fallback: the first sample more than 5 km north of base.
- `calibrated` (full): the first decision after that with a northward
  Transit (NE, N, NW) and position sigma <= 5 m.
- `ce_commits` (CE): the first truth sample more than 5 km north of base.
- **Predicted: happens** (full steps out, CE does not).
- Reported either way: whether it used an Orbit or a Sweep out there, and
  each agent's position error and fuel when it first passes 5 km north.

### Scene 2. The landmark detour (`landmark_detour`, decisions at the mode, as in H4.5)
Ends when the belief is 3 km past the threat centre's latitude.
- **Event and button frame (`landmark`, full):** the first Landmark
  decision before the belief passes the threat centre's latitude.
  Fallback: the truth's closest approach to the threat's edge.
- `fix` (full): the first belief sample, at or after the first landmark
  update following that decision, with a smaller position sigma than at the
  decision.
- `closest` (full): the truth's closest approach to the threat's edge.
- **Predicted: happens** (6/10 in H4.5 at gamma 64, seed 0 among them).
- Reported either way: whether the covariance drives it (re-scoring that
  decision with threat exposure at the mean moves the pick off Landmark),
  closest approach and dwell for both agents.

### Scene 3. Leaving the zone to reacquire GPS (`reacquire_gps`, decisions sampled, 90 min)
A first run of this fixture with this planner, so a new hypothesis.
- **Event and button frame (`leave`, full):** take the first crossing from
  denied airspace into GPS after a Sweep was chosen inside the zone. The
  event is the decision in force at that crossing, if it is not Return and
  a Sweep is chosen later. Fallback: the largest position sigma while
  denied.
- `regained` (full): that crossing.
- **Predicted: does not happen (low confidence).** Optical flow holds the
  in-zone sigma at tens of metres (H4.4, H5.9), far under the 500 m search
  sub-cell, so the search never blurs enough for a fix to be worth the trip.
- Reported either way: the largest in-zone sigma for both agents. Even if
  it leaves, I call the search "blurred" only if sigma at that decision is
  >= 250 m, half a sub-cell. **Predicted: not blurred.**

### Scene 4. The headwind (`headwind_fuel_graded`, decisions sampled, full missions)
The spec's scene is "CE runs short of fuel against a headwind it
underestimated". H5.4 and H5.9a both came out null.
- **Event:** CE lands with less than the reserve, or does not return.
- **Button frame (`ce_lands`, CE):** CE's last truth sample, whether or not
  the event happens.
- `ce_turns_home` (CE): CE's Return decision.
- **Predicted: does not happen** (the stated null).
- Reported either way: fuel at landing against the reserve, and the wind
  estimate against the true wind at Return, for both agents.

### Amendment, Dec 20 2026 (before any recording)
The code was dry-run on seed 101, which no scene uses, to find bugs. `find`
and `holds` disagreed on scene 3's `leave`, and the wording was at fault: a
Sweep whose lanes straddle the zone's edge crosses into GPS and would have
counted as leaving. **Scene 3's event now requires that the decision in
force at the crossing was made inside the zone (by belief) and is a Transit
or an Exit**, and takes the first crossing that qualifies. Also reported:
whether it chose Exit, and whether goal-only would have made the same move
(if it would, information did not drive it). Predictions are unchanged. In
that dry run CE's in-zone sigma reached 371 m and the full agent's 224 m,
so my "tens of metres" above was too low for 90 min in this zone; I leave
the prediction as written.

Scenes 5 and 6 need N8 and N9 and are stated limitations.

### Results, N6 scenes (Dec 20 2026; `web/replays/scene1.json` to `scene4.json`)

| Scene | Event | Predicted | Happened | Verdict |
|---|---|---|---|---|
| 1 | full steps out for GPS, CE does not | yes | yes | as predicted |
| 2 | full takes the Landmark before the threat | yes | **no** | **prediction failed** |
| 3 | full leaves to reacquire GPS (low confidence) | no | no | as predicted; not blurred, as predicted (236 m against 250) |
| 4 | CE lands short of fuel | no | no | as predicted (the null) |

- **Scene 1.** The full agent chose Exit at launch and had GPS at 97 s
  (sigma 92 m to 5 m in a second). At 5 km north it was off by 17 m, CE by
  267 m. It got there at 20:53 against CE's 1:09 and with 37 kg less fuel:
  it swept three cells under GPS first. No orbit.
- **Scene 2.** No Landmark in the full agent's 20 decisions. It searched in
  and out of the zone and its sigma never passed 37 m. Neither agent
  entered the threat (closest 293 m full, 644 m CE).
- **Scene 3.** The full agent's sigma reached 236 m; it was then off by
  546 m. The spread collapsed because a sweep happened to pass a landmark,
  not because the agent sought one. CE reached 279 m, past my blur line,
  and did not leave either. Both cameras caught both targets.
- **Scene 4.** Both landed above the 71 kg reserve (full by 9.4 kg, CE by
  9.0). At its Return decision CE put the 20.0 m/s wind at 20.0.
- **Recorded twice, same flights.** The first recording's truth stream
  slipped by 0.1 s after about an hour (a rounding tolerance in the
  recorder). It was re-sampled with that fixed. Every decision, belief,
  look and free-energy record is equal in the two, and so is the truth at
  every time they share.

### H4.5 and H4.6 re-run on the current planner (Dec 20 2026, after scene 2; `documentation/results/n4_scenes_h45_h46_after_am.jsonl`)

Scene 2 failed on a seed that had taken the Landmark, so I re-ran the
protocol (10 seeds each) to see whether it was the seed or the planner.

| Landmark before the threat | gamma 64, Dec 18 | after rulings ac to am |
|---|---|---|
| H4.5 (flow) | 6/10 | **1/10** |
| H4.6 (no flow) | 4/10 | 3/10 |

It is the planner. The detour survives in 4 of 20 runs, not 10 of 20, and
re-scoring with the threat at the mean moves the choice off Landmark in 3 of
those 4. Which ruling did it is not diagnosed; U_detect (ad) and the
value-to-go changes (ah, ai) are the first places to look, since they pay
for searching nearby cells the old agent flew past. Consequences:
- The claim "landmark detour in 10/20 runs" was true of the gamma-64
  planner before N5 and is not true of the planner N5 measures.
- H4.5's prediction (at most 2/10) is met again, so its strict xfail would
  now fail the scene suite (`-m scene`). Not changed: Daniel's call.
- The other N4 scene results predate the same rulings and were not re-run.

### Landmark detour: what moved it (Dec 21 2026; `documentation/results/n4_detour_bisect.jsonl`)

The H4.5 and H4.6 protocol (10 seeds each, decisions at the mode) flown on
each commit since Dec 18 that changed the planner, then on current main
with one change at a time undone. Tool: `tools/detour_bisect.py`. Count:
runs with a Landmark before passing the threat.

| Code | H4.5 (flow) | H4.6 (no flow) | Note |
|---|---|---|---|
| Dec 18, as recorded | 6 | 4 | gamma 64 results above |
| `bc10952` | 4 | 4 | |
| `40f80cc` (ruling ag) | 4 | 4 | |
| `22752aa` (ah) | 3 | 1 | median run ends at the 3,600 s cap |
| `8ddf80e` (aj) | 5 | 3 | |
| `05d7752` (ak) | 5 | 3 | |
| `91601c6` (al) | 5 | 8 | |
| `7733a22` (am, al revised) | 1 | 3 | |
| current main, am off | 1 | 3 | every decision identical to `7733a22` |
| current main, al revision undone | 5 | 8 | as at `91601c6` |

**Cause: ruling al's revision** (decide the run-out once per goto; Dec 20,
after pilot seed 1001). Ruling am changes no decision in these scenes.
The revision changes how a goto whose target starts inside a turning
circle is flown, and the planner's path model with it, by tens of seconds;
the runs diverge at the first decision after such a goto. That is enough
because the detour is a near-tie: at decisions where the Landmark plan is
not chosen, it is a median 0.07 to 0.09 nats above the best plan, and
within 0.1 nats at more than half of them. Undone, the detour is
covariance-driven in 5 of 5 runs with flow and 5 of 8 without.

The revision stays (it fixed a real flip between running out and pursuing
under estimate noise). The verdicts above are not re-scored. The Dec 18
numbers were measured on the planner of the time and stay the record. The
test file now follows the current planner: H4.5's prediction holds there
(1/10), so its strict xfail was removed with this history in the
docstring; H4.6 stays a strict xfail at 3/10.


---

## N8. Statistics (fixed Dec 22 2026, before any N8 comparison code or run)

**Ruled** (model sec. 11): the seed counts, 200 and 100 (bn); the ablation's
one metric (bo); the pilot gate (bp). The margins stand as drafted, 10 points
and 0.25 targets: Daniel declined a rule that would have moved to 850 seeds
and a 5-point margin if pilot timing allowed.

How N8's comparisons will be scored. Written before any N8 comparison code or
run exists. The hypotheses themselves (H8.x), the encounter set and the
traffic densities are a separate section, still to be written, and must also
be committed before any run. Seed counts and error rates below come from
`tools/n8_power.py`, which simulates paired outcomes and flies nothing.

### What changes from H5.9, and why

| | H5.9 | N8 | Why |
|---|---|---|---|
| Seeds, encounter comparison | 50 | **200** (ruled) | At 50, halving a 20% loss rate is detected in 32% of studies; at 200, in 90% |
| Seeds, upward-link ablation | (50) | **100** (ruled) | Detects 0.21 targets per mission with 80% power (0.23 at cm's 97.5%), against a median of 2 |
| No seed differs between agents | interval [0, 0] | **exact bound** | [0, 0] claims certainty the data do not have |
| Verdicts | three | **four, with "null shown"** | A null needs its own test to be as reportable as a success |

**Seeds (ruled, bn).** 0 to 199 for the encounter comparison, 0 to 99 for the
ablation. Daniel weighed 100 and 50 and kept the larger counts for their
power. Pilot runs are timed. If the timing puts the scored runs above 14 hours
on the laptop (4 processes; 8 at first, raised by Daniel before any scored run), Daniel decides the counts again before anything
is scored, from run time alone.

### Unit, pairing and outcome

- **The unit is the seed.** All agents fly the same seeds. If a seed holds
  several encounters they are reduced to one number per seed, and the
  bootstrap resamples seeds, never encounters.
- **Primary outcome, encounter comparison:** did the seed contain a loss of
  separation (horizontal < 2 km and vertical < 150 m at the same instant),
  yes or no, from the true states.
- **Every seed counts.** A run that crashes is fixed and re-flown for all
  agents. No seed is dropped after its outcome is known.

### Interval and verdicts

Paired differences by seed, mean, percentile bootstrap 95% interval, 10,000
resamples, bootstrap seed 0 (`n5_sweep.boot_ci`, as in H5.9). The margin is
the smallest difference worth caring about, fixed here: **10 percentage
points** of loss rate, **0.25 targets** per mission.

| Verdict | Rule |
|---|---|
| Supported | the interval excludes 0 in the predicted direction |
| Not supported: opposite | the interval excludes 0 the other way |
| Not supported: null shown | the interval contains 0 and lies inside +/- the margin |
| Inconclusive | anything else |

- A supported difference smaller than the margin is reported as supported
  **and** as smaller than the margin.
- H5.9 also called a result "not supported" when the point estimate had the
  wrong sign. That is dropped: a true null has the wrong sign half the time.
- **If no seed differs,** the bootstrap returns [0, 0]. Report instead the
  exact 95% bound on the share of seeds that could differ, 1 - 0.025^(1/n):
  7.1% at 50 seeds, 3.6% at 100, 1.8% at 200. "Null shown" then requires
  that bound to be inside the margin.

### Several comparisons

- **The encounter test needs both baselines.** The spec asks for fewer losses
  than rule-based and than most-likely-intent. The claim is supported only if
  both comparisons are. Requiring both needs no correction. Each is also
  reported on its own.
- **The upward-link test gets one named metric.** The spec says cutting the
  link must worsen "at least one mission metric". With five independent
  metrics to choose from, a link that does nothing would pass about 12% of
  the time. Primary: **targets detected** (bo; *since cm, before any scored run,
  losses of separation as well, each at 97.5%, see H8.6*). Fuel margin looks natural
  but is a poor choice: agents spend fuel down to the reserve whatever
  happens (median margin 0.6 kg in H5.9), so a cost shows up as less
  searching. Every other metric is descriptive.
- Per-density results, and per-geometry results other than the two halves
  below, are descriptive. The primary result pools the whole encounter set.
- **Half the encounters force the choice (ruling bs).** In a forced encounter,
  turning away from the intruder loses sight of it; in a free one, it stays in
  view either way. Even seeds are forced and odd seeds free, 100 of each. The
  label comes from the geometry the encounter is generated with, before any
  agent flies it, and never from what an agent did. The exact test for
  "forced" is in model sec. 5.3 (bx).
- **The two halves** (*descriptive only since cl, see H8.5 below*) **are reported separately, as secondary results,** for the
  risk part and the information part. The information term is expected to pay
  in the forced half if it pays anywhere. In the free half it has little to
  change, so a null there is expected and is not evidence against it. Pooled
  bootstraps resample within each half, so the split stays 100 and 100.
- Each half has 100 seeds, so halving a 20% loss rate shows up in 60% of
  studies there, against 90% pooled. "Inconclusive" in one half is weak
  evidence either way.

- **A fourth agent splits the win in two (ruling br, secondary).**
  "No-information" is full without the intent information gain; risk is still
  computed over all modes. Each step then changes one thing:

      most-likely-intent -> no-information     what risk over all modes buys
      no-information     -> full               what the information term buys

  The two parts add up to full's whole advantage over most-likely-intent.
  Each gets its own interval and verdict by the rules above. They are
  secondary: they cannot make either spec test pass or fail. A win over
  most-likely-intent is credited to the information term only if the second
  part is itself supported.

### Gate: is the question being asked at all?

(Ruling bp.) On pilot seeds (1000 and up, never scored), each baseline must lose
separation in at least 10% of seeds. Below that there is too little to
improve on. The pilot reports the baselines only. The full agent's losses are
not looked at until the scored run, so the encounter set cannot be tuned
toward it. A set that fails the gate may be changed, and each change is
recorded here before the scored run.

### No peeking

Score once, when every seed is complete. No seeds are added because an
interval came close. A run stopped for a defect is archived and not scored;
the defect is described here, and the rerun is complete, on the same seeds.

### Descriptive, always reported

Medians and the worst decile, per agent, of: smallest separation in the seed,
path deviation, extra fuel. For the ablation: confirmed cells (true and
false), threat dwell, fuel margin, failures.

### What this design can and cannot see

Share of studies that come out "supported" when the true loss rates are:

| Baseline, full | 50 seeds | 100 | 200 | 400 |
|---|---|---|---|---|
| 5%, 2% | 0.09 | 0.25 | 0.45 | 0.77 |
| 10%, 5% | 0.18 | 0.32 | 0.59 | 0.90 |
| 20%, 10% | 0.32 | 0.60 | 0.90 | 1.00 |
| 20%, 15% | 0.11 | 0.16 | 0.33 | 0.60 |
| 40%, 30% | 0.20 | 0.35 | 0.60 | 0.89 |

- These are per baseline. Passing both is less likely than passing either.
- They assume half of full's losses fall on seeds the baseline also loses.
  More overlap raises the power, less lowers it.
- With no true difference, false "supported" results stay near or below the
  nominal 2.5% in every case simulated.
- With no true difference, 200 seeds show the null at the 10-point margin in
  98% of studies when the loss rate is 10%, and in 71% when it is 20%. At a
  5-point margin those fall to 17% and 0%, which is why the margin is 10.
- The ablation's figure uses the paired standard deviation of targets between
  planners in H5.9 (median 0.76 over 12 cells). The ablation's own could
  differ. At about 200 s a mission, 100 seeds and two arms are about 11
  core-hours.

### A consequence for H5.9a (reported, not re-scored)

H5.9a's interval was [0.00, 0.00] because no CE mission failed at 0 or at
25 m/s in 50 seeds. By the rule above, up to 7.1% of seeds could still differ.
The verdict (not supported) stands. The interval overstates how sure it is.

---

## N8. Expectations (Dec 22 2026, before any N8 comparison code or run)

Stated so they can be wrong. These are not the hypotheses: H8.x, the
encounter set and the densities are still to be written.

**Daniel, on full against most-likely-intent:** "Full agent to moderately beat
it honestly. At this level of complexity and choice free energy should win id
think."

**Claude, on the same comparison:** a smaller win than that, with
"inconclusive" the likeliest single verdict at 200 seeds. For a win:
uncertainty about intent is large next to the separation (ruling bk), and a
plan that is safe against the likeliest mode can be unsafe against the
second. Against: the tactical level decides again every 1.5 s, so the
baseline corrects a wrong guess soon after the tracker does. Complexity alone
is not a reason. N5's planner chose among up to 2,197 plans and its belief
still bought nothing measurable.

**Open, for H8.x:** the two agents differ in two things at once, risk computed
over all modes and the intent information gain. A win over
most-likely-intent does not say which one earned it. (Settled the same day by
ruling br, the no-information agent.)

**Seen while building, before any scored comparison (Dec 22 2026).** The
information term adds up what a plan learns and does not care when (model sec.
7), and it kept nothing in view that no-information lost in 9 hand-made
scenes. This favours Claude's side of the bet below. Neither bet was changed.

**Which part does the work? Two bets, before any run.** Daniel: information.
Claude: risk. The bet is scored on the information part minus the risk part,
paired by seed, with the same interval. If that interval contains 0, nobody
wins. For Daniel's side: the planner does not predict that its beliefs will
sharpen, so the risk term cannot see that looking makes later choices safer,
and the information term is the only thing in G that rewards keeping the
intruder in view. For Claude's: N5's information terms did not pay, and most
encounters may keep the intruder in view whatever is chosen, which leaves the
term nothing to change.

---

## N8. Hypotheses H8.1 to H8.7 (ACCEPTED by Daniel, Dec 22 2026, before any scored run)

Final wording, after the pilot: both gates pass. **Fixed: Daniel accepted it on
Dec 22 2026, with H8.6 on two metrics (cm) and H8.5 withdrawn (cl).** No scored
encounter or mission had been flown. Intervals, verdicts, margins and the no-peeking rule
are those of "N8. Statistics".

**Agents:** rule-based, most-likely-intent (MLI), no-information, full.
**Loss** means a loss of separation somewhere in the seed, yes or no. Every
difference is written so that positive is the predicted direction.

| # | Status | Difference, paired by seed | Seeds | Prediction |
|---|---|---|---|---|
| H8.1 | spec, primary | loss: rule-based - full | 200 | positive |
| H8.2 | spec, primary | loss: MLI - full | 200 | positive |
| H8.3 | secondary | loss: MLI - no-information (the risk part) | 200 | positive |
| H8.4 | secondary | loss: no-information - full (the information part) | 200 | positive |
| H8.5 | **withdrawn before any scored run (cl)** | H8.4 in the forced half; the same in the free half | | see below |
| H8.6 | spec, primary | targets detected: link on - link cut; losses of separation: link cut - link on (cm) | 100 | either positive |
| H8.7 | spec, fixture | "keep it in view" | 10 | see below |

### Encounter comparison (H8.1 to H8.4)

- **Encounter set (bx and ck; model sec. 5.3):** `world.traffic.encounter_group`,
  seeds 0 to 199, two or three intruders, 120 s. Intent uncertainty is large
  next to the separation (bk) because of the five futures each intruder can
  hold, between 0.375 and 0.625 would lose separation if the aircraft held
  course, and the tracker's top intent averages only 0.76 after 30 s. The
  forced or free label is the first intruder's.
- **What was seen before fixing it:** the aircraft holding course, which loses
  separation in 49% of one-intruder encounters and 82% of ck's; and the
  pilot's losses for the two baselines, on other seeds. The full and
  no-information agents' losses on ck have not been looked at.
- **Ordinary set (bz), diagnostic:** seeds 0 to 99 of
  `encounter(seed, ordinary=True)`, all four agents. Reported with intervals:
  losses, path deviation and extra fuel, and deviation in the encounters
  where no intent would have lost separation. No verdict is drawn from it and
  it changes none. It says whether a win in the main set carries over, and
  whether it is paid for with needless dodging in ordinary traffic.
- **Gate (bp):** each baseline loses separation in at least 10% of pilot
  seeds. The baselines are rule-based and MLI. **Passed on ck: 32% and 14%.**
- **What H8.2 can find.** If MLI loses about 14%, a win needs full to lose
  about half as many. A smaller win will most likely come out inconclusive.
- **The spec's test passes** only if H8.1 and H8.2 are both supported.
- H8.3 and H8.4 add up to H8.2's difference. If H8.2 is supported and neither
  part is, the win is real and its source is unknown, and is reported so.
- **H8.5 is withdrawn (cl, before any scored run).** It was written for
  one intruder per encounter: information should pay where the choice is
  forced, and do nothing where it is not. In ck's set 98 of the 100 seeds
  labelled free contain a forced companion, so the free half no longer asks
  that. Found by counting labels, with no agent flown. The set is not
  changed after passing its gate. The one-intruder set cannot carry H8.5
  either: most-likely-intent loses only 4% of its forced encounters, too few
  to find a win in. The split by the first intruder's label is still printed,
  as a description with no verdict.
- **The bet (br)** is H8.4's difference minus H8.3's, on all 200 seeds. It is
  scored and reported, and is not a hypothesis.

**No win without its price.** An agent that flees every encounter loses no
separation and is useless. So each verdict on H8.1 to H8.4 is printed with
the paired differences in path deviation and extra fuel beside it, with
intervals. They do not change the verdict. A win that costs more deviation or
fuel, interval excluding 0, is described as bought.

### Upward link (H8.6)

- Full agent in both arms. In the cut arm the mission level never receives
  encounter costs and keeps its prior.
- **Traffic densities by region (bi, cj):** 4 of 9 regions, drawn by
  seed, have 24 encounters per hour flown there; the others have 1.
- **Gate (ch, in place of bt):** on pilot seeds, in at least half the missions,
  at some decision after at least one intruder has been met, the mission
  level's most probable action differs from what it would be on the same
  belief with the prior's charge. Both are scored inside one flight, so
  chance in the choice of action plays no part. The pilot reports only this
  and the number of intruders met, never targets or any other outcome.
- **Missions (ch):** N5's base cell (20 km zone, 20 m/s, 20% dropout),
  about 70 minutes each.
- **Settled by the pilot.** Gate bt was too easy and ch replaced it. Traffic by
  region was too thin at 12 per hour and is now 24 (cj). At that rate the
  gate passes, at 85% of 20 missions. The link reaching decisions is not
  yet the link improving them, which is what H8.6 asks.
- **Two named metrics (cm, in place of bo's one).** Targets detected, and losses
  of separation per mission: the number of intruders with which separation
  was lost, from the true states. A loss does not end a mission, so it costs
  no targets, and a link that steers around busy regions could prevent
  losses and still find fewer targets. Targets alone would call that a
  failure. Found while explaining H8.6 to Daniel, before any scored run.
- **Scoring.** Each metric gets a 97.5% interval, so the two together keep the
  5% error rate (Bonferroni). Verdicts are the four of "N8. Statistics", with
  margins 0.25 targets and 0.10 losses per mission. The margin decides
  between "null shown" and "inconclusive", never "supported". If no seed
  differs, the bound is 1 - 0.0125^(1/n), 4.3% at 100 seeds.
- **The spec's test passes** if either metric is supported. If one is supported
  and the other is opposite, it passes and is reported as a trade.
- **What was known when this was chosen:** one loss by the full agent in pilot
  mission 1010, seen by accident. How often it loses separation in missions
  is unknown; if rarely, the losses metric cannot settle anything.
- If the gate fails, H8.6 is reported as not testing its question, and the
  spec test as open, not failed.

### Fixture "keep it in view" (H8.7)

- One fixed scene (cf; `experiments/n8_scene.py`), 10 seeds changing only sensor noise and
  turbulence, scored by count as in N4.
- **Prediction (bu):** in at least 8 of 10, full keeps the intruder
  inside the field of regard until its intent resolves, meaning the first
  time one mode's probability reaches 0.9. In at least 8 of 10, rule-based
  loses sight of it before then.
- No-information flies the same scene, reported beside them. If it holds the
  intruder in view as often as full does, the scene does not show the
  information term at work, and the page must not say it does.
- The scene is not tuned after a scored run (spec rule 8).
- **Result (Dec 22 2026, seeds 0 to 9, scored once): passes.** Kept in view
  until resolved: full 10/10, rule-based 0/10 (it lost sight first in all 10).
  **No-information 10/10 and most-likely-intent 10/10 as well.** So the scene
  shows a model-based agent against a blind rule. It does not show the
  information term at work, and the page must not say it does.
- How the scene was chosen: on noise seeds 100 to 102, from 11 candidates. In
  none of the 9 tried with the final planner did full keep in view an intruder
  that no-information lost. In one it was the other way round.

### What each outcome would mean

| Result | What may be claimed |
|---|---|
| H8.1, H8.2 and H8.4 supported | belief-aware planning prevents losses, and looking is part of why |
| H8.1 and H8.2 supported, H8.4 null shown | risk over all intents does the work; the information term adds less than the margin |
| H8.1 supported, H8.2 null shown | a model beats a fixed rule, and doubting the likeliest intent adds less than the margin |
| H8.1 or H8.2 opposite | the full agent is worse than a simpler one; reported first, not last |
| Any inconclusive | the difference is unresolved at these seeds, never "no effect" |

---

## N8. Tracker test (ruling bv, Dec 22 2026, written before any tracker code)

- **Exact answer.** Given a mode sequence the model is linear and Gaussian, so
  one Kalman filter per sequence, weighted by its likelihood and its Markov
  probability, gives the exact intent probabilities. All 4^k sequences are
  kept at return k.
- **Tracks.** 50, seed 0, 8 returns each, 1 s apart (65,536 sequences at the
  end). Drawn from the tracker's own model: starting mode uniform over the
  four, switches from its transition matrix, start 2 to 6 km away at any
  bearing. So the test measures the IMM's merging, not whether its model fits
  real traffic.
- **Error at one return:** the largest of the four intents' absolute errors.
- **Pass:** the mean over all tracks and returns is at most 0.05, and the
  largest is at most 0.15.
- **Reported, not scored:** the same with switches four times as frequent,
  where merging should hurt more.

### Result, N8 tracker test (Dec 22 2026; `python/tests/test_n8_imm.py`)

- **Passes as registered:** mean error 0.0001 (limit 0.05), largest 0.0038
  (limit 0.15). With switches four times as frequent, 0.0003 and 0.0048.
- **The registered test is weak, and the pass means little.** After 8 returns
  the exact answer's top intent averages 0.35, where 0.25 is a blind guess,
  so there is almost nothing to get wrong. Three of four deliberate defects
  pass it too: no mixing, dropped spread, ignored switching. Only swapping
  left and right fails. Unit tests now catch all four.
- **On 30 s tracks (31 returns, 50 tracks, not registered) the mean passes and
  the largest does not:** 0.012 and 0.21. Errors pass 0.15 at 3 of 1,550
  returns, on 3 tracks. 4^31 sequences cannot be enumerated, so the reference
  merges only sequences that agree on their last 6 modes. Two depths of it
  agree to 0.03, which does not change the outcome. The top intent averages
  0.71 at the end.
- **Consequence for ruling bu.** Turns reach 0.9 in 13 to 18 s; a straight
  intruder almost never does (model sec. 5.3). The "keep it in view" scene
  needs a turning intruder, or "resolved" never happens.
- **bw, vetoed:** the 30 s test does not join the registered one; its result
  above stays as a diagnostic. In its place, a check on what matters: how
  often the planner picks a different plan on the tracker's belief than on
  the near-exact one.

---

## N8. Consistency test of the upward link (proposed cg, Dec 22 2026, written before the link's code)

What the tactical level reports upward must be what was flown, and what the
mission level charges must be what it expects to be billed.

- **Report against flight.** Recompute each engagement's cost from the true
  states with the shared table. The report, made from beliefs, must agree
  within 10% or 0.1 nats, whichever is larger, except for the part that prices
  a loss of separation: the agent reports its own probability of a loss, and
  the truth is yes or no.
- **Charge against bill.** With traffic drawn from the mission level's own
  prior, the average charge for crossing a region equals the average cost
  then incurred there, within 3 standard errors.
- **The cut arm learns nothing.** Its belief is the prior at the end of the
  mission, bit for bit.
- **No traffic, no change.** With the link in place and no encounters, a mission
  is flown exactly as before N8's link existed. *Corrected before the test was
  run:* also with nothing charged for expected traffic. The prior itself
  charges a little per minute flown, so the rule as first written could not
  hold.

**Result (Dec 22 2026): all four pass** (`python/tests/test_n8_link.py`).

---

## N8. Pilot log (seeds 1000 and up, never scored)

Every change made to a set that failed a gate is recorded here (ruling bp).
`python/experiments/n8_pilot.py`, rows in `documentation/results/n8_pilot.jsonl`.

**Gate bp, encounter set (Dec 22 2026, 50 pilot seeds, baselines only). Fails.**

| Encounter set | Rule-based loses | Most-likely-intent loses | Gate (10% each) |
|---|---|---|---|
| bx, as accepted (20 s before any loss) | 20% | **6%** | fails |
| tried: 12 s before any loss, closest at 15 to 45 s | 34% | **4%** | fails |

- Less warning made the rule worse and most-likely-intent no worse. Reading: an
  agent that decides again every 1.5 s and clears an intruder by climbing in 9
  s barely needs to doubt its likeliest guess. Its few losses leave the full
  agent almost nothing to win: from 6% to 2% would be found in fewer than half
  of studies at 200 seeds.
- The set is back at bx. No third variant was tried: searching for a set on
  which a baseline fails is a choice for Daniel, made before it is flown.

**Gate ch, the link (20 pilot missions, traffic as in by). Fails.** The link
changed the top choice after a meeting in 25% of missions (gate: 50%), 20 of
593 decisions. Seven missions met no intruder. Two changes follow, both
proposed: ci (how the cost of an encounter is learned) and cj (more traffic).
Not flown again yet.

**Seen by accident.** Tracing why mission 1010 went home early showed one loss
of separation by the full agent in that mission. The pilot is not meant to
show its losses. It is one event on an unscored seed and no choice above
rests on how often it happens.

**Gate bp, second set (ruling ck), defined before it is flown.** Two or three
intruders at once (model sec. 5.3), 50 pilot seeds, the same two baselines, one
try. If either loses separation in under 10%, the scored set goes back to bx,
H8.1 is scored on it, and H8.2 to H8.5 and the bet are reported as not
testable here, with this log as the reason.

*Result (Dec 22 2026): passes.* Rule-based loses separation in 32% of 50 pilot
encounters, most-likely-intent in 14% (forced 20%, free 8%). The second is 7
of 50, so its true rate could be anywhere from about 6 to 27%: the gate is
passed, not with room to spare. Ruling ck's set is the scored one.

**Gate ch, second pilot (rulings ci and cj). Passes.** The link changed the top
choice after a meeting in 85% of 20 missions, 75 of 674 decisions. Missions
met a median of 10 intruders (0 to 16); two met none.

**Timing (3 pilot seeds, two at a time on the cloud machine).** Mean seconds a
run: full 84, no-information 17, most-likely-intent 18, rule-based under 1; a
mission 590 linked and 554 cut. The scored runs come to about 42 core-hours,
or 10.4 hours on 4 processes at that speed, against the 14-hour limit. Three
seeds is a rough guide (missions took 124 to 831 s), and the laptop's speed
is not measured.

**Labels in ck's set, counted before any scored run.** 98 of the 100 seeds whose
first intruder is free contain a forced companion. H8.5 is withdrawn for it
(cl).

---

## N8 scene 5, "Keep it in view" (written Dec 22 2026, before it is recorded)

The page's fifth scene. It is H8.7's fixture, already scored, flown again
with a recorder: **seed 0**, the first of the ten, by the full agent and the
rule-based one (the spec's pair). Code: `python/experiments/n8_record.py`.
The recording must reproduce the scored flight's numbers exactly, or it is
not written.

**What is already known.** Everything but the pictures. In the scored run,
seed 0's full agent was sure of the intent at 19 s with the intruder in view
throughout, and the rule-based agent lost sight of it before 11 s. So this
scene tests nothing. It illustrates H8.7, and the page gives the ten-seed
counts for **all four** agents: no-information and most-likely-intent also
kept it in view in 10 of 10, so the page says the scene does not show the
information term at work.

- **Button frame (`resolved`, full):** the first sensor sweep at which one
  intent's probability in its own tracker reaches 0.9, with the intruder in
  view at every sample until then. Fallback: the last frame.
- `turns_away` (rule): its first maneuver, to the side away from the intruder.
- `loses_sight` (rule): the first truth sample (2 Hz) with the intruder
  outside the field of regard, before any intent has reached 0.9. The scored
  run looked once a second, so this may be up to a second earlier.
- **Reported either way:** seconds out of view and the nearest distance for both
  agents, whether either lost separation, and in how many of the full
  agent's decisions the information term changed its pick.
- One frame is one flight. How often is the ten-seed count.

**Recorded Dec 22 2026: it happened as written.** The full agent is sure at 19 s
with the intruder in view throughout; the rule turns away at 3 s and loses
sight at 10.5 s, its best guess then 41% and wrong. Neither lost separation,
and **the rule gave more room**, 3.3 km at the nearest against 2.7 km. After
it was sure, the full agent also let the intruder out of view, for 4.5 s. The
information term changed its pick in 4 of 27 decisions. The page says
all of this except the 4 of 27, which is in the file.

Recorded twice. The first recording gave the rule a plan risk of 0 where it
had nothing tracked, instead of none. A field-by-field comparison of the two
files shows only that and the commit differ.

---

## N8. Results (scored once, Dec 23 2026)

1,400 runs, flown on Daniel's laptop from commit `401f1c4`, pushed as `fda0529`.
Rows in `documentation/results/n8_compare.jsonl`, scores in `n8_scores.json`.
Rescoring the rows on another machine gives the same scores, and 20 encounters
flown again there (seeds 115, 123, 135, 178, 185, all four agents) match the
laptop's rows.

| Agent | Lost separation, of 200 | Ordinary set, of 100 | Median deviation (m) |
|---|---|---|---|
| full | 27 (13.5%) | 1 | 522 |
| no-information | 25 (12.5%) | 1 | 570 |
| most-likely-intent | 37 (18.5%) | 3 | 220 |
| rule-based | 68 (34%) | 6 | 3,501 |

| # | Difference | Mean [interval] | Verdict |
|---|---|---|---|
| H8.1 | loss, rule-based - full | +20.5 points [+13.0, +28.0] | **supported**, and with 2.8 km less deviation |
| H8.2 | loss, MLI - full | +5.0 [0.0, +10.0] | **inconclusive** |
| H8.3 | loss, MLI - no-information | +6.0 [+1.0, +11.0] | **supported, bought**: 449 m more deviation [359, 544], and more fuel |
| H8.4 | loss, no-information - full | -1.0 [-3.5, +1.5] | **null shown** |
| H8.6 | targets, link on - cut (97.5%) | -0.05 [-0.22, +0.12] | **null shown** |
| H8.6 | losses per mission, cut - link on (97.5%) | +0.14 [-0.06, +0.34] | **inconclusive** |
| Bet | H8.4's difference - H8.3's | -7.0 points [-13.0, -1.0] | Claude (risk) |

**The spec's two comparison tests are not passed.** "Fewer losses than both
baselines" needs H8.1 and H8.2, and H8.2 is unresolved. "Cutting the link
worsens a mission metric" needs either half of H8.6, and neither is
supported.

- **What may be claimed:** a model-based agent beats a fixed rule, clearly and
  at less cost. Against the agent that trusts its likeliest guess the
  difference is unresolved, never "no effect" and never "nearly".
- **The information term adds nothing worth having here** (H8.4), as in N5 at
  mission scale. Its effect lies between 3.5 points worse and 1.5 better.
- **Doubting the likeliest guess does help** (H8.3), at the price of longer
  detours. H8.3 is supported and H8.2 is not because the full agent lost
  separation in two more encounters than no-information did, which is within
  chance (H8.4).
- **H8.2 sits exactly on the line.** Its lower end is 0.0, and the rule needs it
  above 0. It is 0.0 under each of 100 other bootstrap seeds, so the verdict
  does not hang on the resampling. A 5-point difference was never likely to
  be found at 200 seeds ("What H8.2 can find", written before).
- **Exploratory, not registered:** with the link the aircraft met fewer
  intruders, 6.8 against 7.5 per mission (difference -0.77 [-1.43, -0.14]).
  So the link does steer around traffic. Whether that is safer is what H8.6's
  second half leaves open.

### A planner defect the missions exposed (not registered)

**38 of the 200 ablation missions failed** (21 linked, 17 cut): 35 ran out of
fuel and 3 stayed under threat past the limit. The full agent failed 0 of 50
in the same cell with no traffic (H5.9). Failures rise with the traffic met:
0 of 8 missions that met none, 57% of the 14 that met 15 or more.

**Cause, in all five fuel failures traced** (28, 43 and 95 linked, 29 and 46 cut;
`tools/n8_fuel_trace.py`, rows in `results/n8_fuel_traces.jsonl` for the last
four). `c_fuel` is 50 nats x P(fuel left < fuel home + 10% reserve). Once
that probability is 1 for every plan, every plan pays the same 50, so Return
has no advantage left and any search gain beats it. In the four, fuel left at
that moment was 3 to 11 times what flying home needed. None of the 16
decisions after it was to return. Mission 28 passed 2 km from base with fuel
to land, and kept sweeping.

- It is the mission planner's defect, from N4 and N5, not the tactical level's.
  Dodging uses fuel the planner had not counted, which takes it past the
  line far more often. N5's 7 planner failures were also all fuel; whether by
  this route is not checked.
- **The verdicts stand as scored.** Both arms fly the same planner, and no run
  is dropped. But H8.6 was measured with about a fifth of its missions ending
  this way, so it is the link's worth on a flawed planner.
- **Not fixed here.** A fix changes the planner that N4 to N8 measured. It
  needs a ruling, a test that fails on today's planner, and new seeds for
  any comparison flown again.

---

## The fuel fix (ruling cn): what must hold (written Dec 23 2026, before the fix is flown)

`python/tests/test_n8_reserve.py` was run on the planner that flew N8 first: 12
of its 13 tests fail there. Near base, with fuel to land and 90%, 50% or 20%
of the reserve left, all three agents pick a transit and the fuel charge
differs between plans by exactly 0. The checks below re-fly missions
(`tools/fuel_fix_check.py`). They are checks of a repair, not hypotheses
about the agent, and the scored N8 results are not touched.

1. **The traced failures.** Missions 28, 43, 95 (linked) and 29, 46 (cut), same
   seeds: all five return with fuel left. Pass: 5 of 5.
2. **N5's 7 planner fuel failures**, same seeds, agents and prices, no traffic.
   Whether they had this cause is unknown. Reported: how many now return.
   No pass mark, but any that still runs dry is traced.
3. **Without traffic, healthy missions stay healthy.** N5's base cell, full
   agent, seeds 1000 to 1019 (not scored anywhere), flown with and without the
   added charge. Pass: no failure with it where there was none without it.
   Targets and time are reported as paired differences. Identical flights are
   not expected: the last turn for home is where the charge acts.
4. **Reported for every flight:** the fuel left on landing, so that a planner
   which lands on fumes is not called fixed.

### Results of the fuel-fix checks (Dec 23 2026; rows in `results/fuel_fix.jsonl`)

*Changed after the code existed, before any mission flew:* the first test asked
for Return as the very next action. The fixed planner instead flew home by
transits toward base, for the same fuel, searching on the way. The test now
follows the planner's choices until it lands, which is what matters: N8's
planner never lands, the fixed one lands having spent at most a tenth of the
reserve on the way.

1. **Traced failures: passes, 5 of 5.** They land with 56% to 101% of the reserve.
2. **N5's 7 planner fuel failures: 6 had this cause and all 6 now return**, with
   49% to 97% of the reserve. The seventh (z15_w20_d0, full, seed 7) runs dry
   with and without the fix. Traced below.
3. **Calm missions: passes.** All 20 are identical with and without the charge,
   to the same flight time and targets. One of them, seed 1015, runs dry in
   both, for the seventh's reason.

**A second defect: Return can circle the base in strong wind.** In both cases
the planner chose Return in good time, 3 km out with 17 kg left, and the
aircraft then circled for nine minutes without coming within the 400 m that
counts as arriving. Ruling al's run-out flies level to 2 turn radii before
turning back. Heading into a strong wind that is a little short: the turn is
blown past the target and the run-out starts over. On the steering alone
(1,500 random starts 0.5 to 5 km out, steady wind), returns taking over 5
minutes: 0% up to 15 m/s, 0.2% at 20, 2.3% at 25. With a run-out of 2.5 radii:
0.1% at 20 and 0.3% at 25; 3 radii is worse again. Flown with 2.5 as a trial,
both missions land with 13 kg left.

Not changed: it is steering, not cn. **Proposed co:** Return runs out to 2.5
turn radii.

### The return fix (ruling co, approved Dec 23 2026): what must hold (written before it is built)

Return runs out to 2.5 turn radii (`mission.return_runout`); every other
fly-to-a-point primitive keeps ruling al's 2. Recorded runners stay at 2.

1. **Steering** (`python/tests/test_n8_return.py`), on 3,000 new random starts 0.5 to 5
   km out, not the ones 2.5 was chosen on: at 0, 10, 20 and 25 m/s at most
   0.5% take over 5 minutes, none takes 15, and the average return is under
   12 s longer than before.
2. **The two missions that circled** (N5's z15_w20_d0 full seed 7, and calm seed
   1015) return with fuel left. Pass: 2 of 2.
3. **Nothing that worked is broken.** The 5 traced missions, N5's other 6 and
   the other 19 calm ones, flown with both fixes: all 30 return.

**Results (Dec 23 2026; rows marked `co` in `results/fuel_fix.jsonl`): all three
pass.**

1. **Steering passes** at all four winds. On N8's steering the start that
   circled fails its test, and at 25 m/s more than 1.5% of the 3,000 take over
   5 minutes.
2. **Both missions that circled return,** with 83% (N5's seed 7) and 81% (calm
   seed 1015) of the reserve.
3. **All 32 missions return with both fixes,** the lowest landing with 49% of the
   reserve. Of the 20 calm ones, 16 are the same length to the tick. Two take 20
   and 26 s longer over the wider run-out. One, seed 1018, gets home 123 s
   sooner: it had been circling briefly too. Targets found are the same in
   all 20.

**What this does not show.** 32 missions, most of them chosen because they had
failed. How often the repaired planner fails in general, with traffic, is not
measured; the H8.6 missions have not been flown again.

---

## N9. Hypotheses (drafted Dec 23 2026, before any scored flight; **approved by Daniel Dec 23 2026, H9.8 added, still before any scored flight**)

The question (spec): a heavy, slow aircraft often cannot escape on a detected
hazard; can it on an inferred one? Three agents share tracker, beliefs, look-ups,
maneuver choice and release (model sec. 8), and differ only in what triggers them:
**full** (inferred or detected), **detection-only**, **no reflex** (the tactical
level alone). "Breach" means traffic inside the reflex volume, 670 x 137 m, at truth.
Code: `experiments/n9_compare.py`. Seeds from 0; pilot seeds (90000 up) are never scored.

| # | Status | Difference, paired by seed | Events | Prediction |
|---|---|---|---|---|
| H9.1 | spec, primary | breach: detection-only - full, traffic picked up 8, 10 or 12 s before entry | 150 seeds x 3 | positive |
| H9.2 | spec, primary | the same at each of 6, 8, 10, 12, 15 and 20 s: full not worse by 10 points | 150 at each | holds at all six |
| H9.3 | spec, primary | stall margin lost on approaches with a cell: detection-only - full | 100 | positive |
| H9.4 | spec, primary | mean height of full's ROC curve above the purely reactive detector's (db) | 100 hazards, 100 passing | positive |
| H9.5 | spec, primary | tours, link cut - link on: false activations; hazards let through | 60 tours of 24 | either positive |
| H9.6 | spec | no hazard event engages the reflex twice | 1,000 | **fails**, in about 1% |
| H9.7 | secondary | breach: no reflex - full, 8 to 12 s | 150 seeds x 3 | positive |
| H9.8 | secondary | mean height of full's ROC curve above detection-only's, the belief's veto kept | the flights of H9.4 | little or no gap |

**How it is scored**

- The unit is the seed: the three onsets of one seed are the same traffic, so they
  are averaged first. Percentile bootstrap, 10,000 resamples, 95%; the four
  verdicts of "N8. Statistics", margin 10 points.
- **H9.1 and H9.2 together are the spec's onset test** ("at least as often at every
  onset time, and more often at short ones"). "At least as often" is read as: the
  95% interval lies above -10 points at every onset. At 6 s no maneuver is quick
  enough, so nothing is expected there; "short" is 8 to 12 s.
- **H9.4.** Full is flown at seven engaging levels (0.05 to 0.9), the detector at five
  ranges (1,000 to 5,000 m), so it may buy time by looking farther out. The detector
  here is *purely reactive*: it dodges whatever it detects. Detection-only as flown in
  H9.1 also asks the belief whether a dodge would help. That makes it a strong
  baseline at 1,500 m, but given a long range it is always detecting, and then the
  belief alone decides: full under another name (ruling db, found in a trial run on
  pilot seeds).
- **H9.8** scores that other curve the same way, as its own hypothesis. db makes H9.4
  easier to win: beating a detector that dodges everything shows that a belief beats
  blind reacting, not that inferring early beats detecting. H9.8 asks the harder
  question, and little or no gap is expected.
  Both curves start at no reflex. Settings are joined by straight lines. The
  statistic is the mean vertical gap over the false-activation rates both reach
  (ruling da). The share of that range where full is on top is reported beside it.
- **H9.5.** Two named metrics, 97.5% each, margins 0.25 per tour. If one is supported
  and the other opposite, it passes and is reported as a trade.
- **H9.6** is the spec's own wording. In the pilot 1 of 64 traffic flights engaged
  twice, a new hazard made when the tactical level steered back toward the
  traffic. So it is expected to fail as worded. Reported beside it: the shortest
  time between a release and the next engagement, which chatter would make tiny.
- **No win without its price.** Beside H9.1 and H9.7: deviation and fuel, the lowest
  airspeed, near mid-air collisions, and how many dodges the reflex *spoiled*, traffic
  that the tactical level alone would have cleared and full let in.
- H9.1 to H9.6 are each a spec test and each is reported on its own. None is dropped
  or added after a scored flight.

**What was known when this was written.** The pilot (model sec. 8): full lets in fewer
at 8 to 12 s, none of the three can do much at 6 s, and shear shows the largest
gap. The pilot shaped the reflex's rules, so it is no evidence for them. Power, from
the pilot's rates (`tools/n9_power.py`): at 150 seeds H9.1 is found 99% of the time
if the true difference is the pilot's 10 points, and 55% if it is half that. The ROC
curves and the tours have been flown only to try the code, on 7 and 2 pilot seeds.
There the reactive detector dodged most harmless traffic. In both tours the open region's
engaging level rose to about 0.8, the contested one stayed near 0.4, and the outcomes
were the same with the link and without. So H9.5 may well be null: the reflex raises
few false alarms to begin with.

**Time.** About 34 hours of one core here, so roughly 9 to 12 hours on 4 processes.

**What each outcome would mean**

| Result | What may be claimed |
|---|---|
| H9.1, H9.2, H9.3 supported | acting on an inferred hazard clears hazards that waiting for detection does not |
| H9.4 supported, H9.8 null shown | the belief does the work: a detector that sees far enough and consults it does about as well, so the early trigger matters mainly when detection range is short |
| H9.8 supported | inferring early beats detecting at any range tried |
| H9.1 supported, H9.4 not | inferring helps at the settings chosen, but a longer detection range may buy the same |
| H9.1 null shown, H9.7 supported | a fast reflex helps; inferring adds less than the margin |
| H9.3 supported, H9.1 not | the claim holds for wind shear only, and the page says so |
| H9.5 null shown | the downward link does nothing here, and the page must not say it does |
| Any inconclusive | unresolved at these seeds, never "no effect" |

---

## N9 scene 6, "The early dodge" (written Dec 25 2026, before it is recorded)

The page's sixth and last scene, the spec's "inferred dodge". It is the wind-shear
half of the fixture of N9 spec test 2, `fly_approach(0, agent, strength=20)`, flown
again with a recorder by the full agent and the detection-only one (the spec's pair).
Code: `python/experiments/n9_record.py`. A recorded flight must equal the same
flight without the recorder exactly, or it is not written.

**What is already known.** Everything but the pictures. The fixture was a test
before N9 was scored, and the scored approaches (H9.3, seeds 0 to 99, cells of
17 to 28 m/s) are other flights. Its cell is 20 m/s, 1,000 m wide, 3,000 m down the
path. In a trial of the recorder the full agent began its escape at 63.5 s on
inference and never went under 1.258 times stall speed. The detection-only agent
fell under the 1.2 margin at 74.7 s and reacted at 75.6 s. So this scene tests
nothing. It illustrates H9.3, and the page gives the 100 scored approaches beside it.

**Why wind shear and not traffic.** The fixture has a traffic half too
(`conflict_event(90004, 10.0)`), where the early dodge also wins. H9.1 did not bear
that out over 150 seeds, so a traffic scene would show the exception. The page
says so next to the scene.

- **Button frame (`escapes`, full):** the first reflex tick at which it flies the
  escape, set off by the belief with nothing detected yet. Fallback: the last frame.
- `margin_gone` (detection-only): the first truth sample (10 Hz) under 1.2 times
  stall speed, with no escape begun.
- `reacts` (detection-only): the first tick at which it flies the escape.
- **Reported either way:** the lowest speed of both, what set each off, the seconds
  between the two reactions, and how many of the scored approaches each agent lost.

**Recorded Dec 25 2026: it happened as written.** The full agent starts its escape at
63.5 s on inference, at a hazard probability of 0.41, and never goes under 1.258
times stall speed. The detection-only agent goes under the margin at 74.7 s, reacts at
75.6 s and reaches 1.111.
