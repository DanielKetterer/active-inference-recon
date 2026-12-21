# Milestone notes

Each milestone ends with a short note on what surprised me (spec rule 11).

## N1. Aircraft and world (Dec 18 2026)

**Built**
- `aircraft/guidance3dof.py`: the 3-DOF model, command limits with a stall
  margin at the current bank, a power-limited speed change, and fuel flow
  from the drag polar.
- `world/wind.py`: a steady wind plus horizontal Dryden turbulence,
  discretized exactly.
- `world/zones.py`, `world/scenario.py`: the seeded generator and four
  fixtures, one per mission-level scene.
- `sensors/`: one module per sensor.
- `demos/demo_n1.py`: the demo flight and figure.

**Tests:** 53 new, all passing. Every acceptance test listed in the spec
for N1 is among them. The Dryden check's worst band error is 5.9%, against
a limit of 10%. A second check shows the spectrum test fails on a series
built with half the scale length, so it is not vacuous.

**Not built, as stated limitations**
- The vertical gust. It changes no decision at fixed altitude, so it comes
  with N7.
- Microburst cells (N9) and intruder motion (N8). The traffic sensor exists
  and is tested on synthetic intruders.
- Fixtures for scenes 5 and 6 (N8, N9).

**What surprised me**

1. **Every speed the aircraft may fly is on the front side of the power
   curve.** The minimum-power speed (53 m/s) and the best-range speed
   (69 m/s) both sit below the stall-margin floor (67 m/s level, 80 m/s at
   45 deg).
   - Flying slower always saves fuel. At 75 m/s the aircraft uses 0.20
     kg/km, against 0.27 kg/km at cruise, about 24% less.
   - The primitives all fly at cruise, so the mission level cannot use that
     saving. "Slow down to stretch fuel" is a real decision, most of all in
     the headwind scene, so a slow-cruise variant of Transit is a candidate
     for N4.
   - I have not added it. Principle 4 says to wait until a decision shows
     it is needed.
2. **The calibrating orbit blinds optical flow.** The orbit flies at 45 deg
   (ruling g), and flow is assumed unavailable above 35 deg, so it sees no
   flow at all. Outside a zone that costs nothing, because GPS does the
   calibration (R1 finding a). Inside a zone, a flow-only orbit gets no flow
   at 45 deg, so a shallower orbit is the only kind that helps. The cap is
   an assumption with range 25 to 45 deg, and N2 should test both sides of
   it.
3. **A cell takes about 220 s to sweep, not 150 s.** A 1 km swath and a
   1.08 km turn radius mean adjacent lanes cannot be flown back to back. A
   three-lane racetrack with run-outs took 219 s, which is outside the range
   I had assumed. I set the value from the measurement and updated the
   budget table (model sec. 10). At the ruled 25% coverage, the mission is
   now about 6 h simulated, about 4x the spec's compute estimate. N4's
   timing will show what that costs.
4. **The demo pilot catches GPS again on its run-outs.** The racetrack's
   run-outs cross the jammed zone's north edge, and GPS comes back briefly
   each time. A real agent would get the same free fixes at a zone boundary.
   That is the "reacquire GPS" scene happening on its own, which is a good
   sign for scene 3.

## N2. Navigation filter (Dec 18 2026)

**Built**
- `estimation/nav_ekf.py`: the filter, as pure functions plus a thin
  stateful wrapper.
- `inference/free_energy.py`: carried over from the maze unchanged, with its
  tests.
- `sim/flight.py`: the flight harness of truth, sensors and filter, flown by
  a test pilot who reads the truth.
- `demos/demo_n2.py`: the demo and figure.

**Tests:** 111, all passing. NEES criterion, ruled Dec 18 2026: never
overconfident. A guard also fails if the conservatism passes 25% (see 4
below). The spec's N2 results:

- F equals the surprise on every update, to about 1e-14.
- Flow-only flight never shrinks the heading-bias variance, straight or
  orbiting (amended test a).
- One orbit with GPS shrinks the largest calibration variance about 90x.
- A Landmark then an Orbit inside a zone shrinks b's variance 86x, while a
  flow-only orbit leaves it at 1.00x.
- Position covariance grows more than 20x in a zone and is back within 2x
  of its pre-zone level 10 s after exit.

**What surprised me**

1. **The EKF invented information about heading bias.** R1 proved flow
   cannot see b. With the wind held in world coordinates, the filter still
   gained 500x information on b from 10 minutes of flow-only flight. Each
   update was linearized at a slightly different wind estimate, so the
   blind direction kept moving, and the information piled up across
   directions. This is the known EKF spurious-observability failure, and
   here it would have let the planner believe flow-only orbits calibrate
   heading. The fix is a change of coordinates, not a patch: hold the wind
   in the heading sensor's own frame, where flow has no b in it at all.
2. **Linearizing at a noisy sample biases the estimate.** Using the same
   noisy airspeed sample in both the Jacobian and the innovation made gain
   and error correlated. k crept by about 0.03 every 100 s in straight
   flight, far outside its prior. A test now shows the bias with the naive
   choice and its absence with the fix.
3. **Gusts had to become states.** As white noise they made the wind 3x
   overconfident (1 Hz GPS velocity sees correlated gusts as independent
   evidence). Two gust states fixed that.
4. **The filter ends up about 15 to 20% conservative,** never overconfident.
   ANEES is 4.9 against a band of 5.4 to 6.7. The remaining gap is the gust
   model's shape: first order and isotropic, against the truth's
   second-order lateral Dryden gust in body axes. Matching it exactly takes
   3 gust states in body axes. I tested a truth with the matched shape, and
   it closed about half the gap. Daniel ruled that "never overconfident" is
   the criterion, so the simpler gust model stays.
5. **Scene 1 may not happen as written.** GPS and flow together fix b in
   straight flight, because they see the same velocity in two frames. The
   airspeed scale stays unknown, but along-track drift depends only on the
   sum the flow measures. In the `calibrate_edge` fixture, the orbit before
   the zone changes the in-zone position sigma from 59 m to 55 m. In any
   case, errors of about 100 m in a short transit are small next to 3 km
   cells. Calibration earns its fuel only on long stays in a zone, especially
   with flow dropouts. N4's planner will decide by information gain, and if
   it skips the orbit, that is the right answer for that scenario. I won't
   tune the fixture until it orbits (rule 8).

## N3. Search map (Dec 18 2026)

**Built**
- `world/geometry.py`: the exact area of a disk inside a rectangle.
- `estimation/search_map.py`: a categorical per cell over sub-cell
  location, attribution through the position belief, free energy per look,
  and expected information per look.
- The harness now updates the map at every camera look.
- `demos/demo_n3.py`: the demo and figure.

**Tests:** 13 new, 124 in all, all passing.
- With zero position uncertainty, the update matches hand-computed Bayes to
  1e-12.
- Attribution matches a quasi-Monte Carlo over positions within 1%, at
  sigma 300 m, sigma 1.5 km, and a skewed ellipse.
- A wider ellipse spreads a detection over more cells and teaches strictly
  less: from 1 cell and 0.39 nats at zero sigma to 81 cells and 0.03 nats at
  2.5 km.
- The summed VFE equals the summed surprise.
- Expected information equals the KL averaged over outcomes.
- Repeated looks deplete only the ground they cover.

**Demo:** the same sweep over a target cell, flown twice in the
`reacquire_gps` fixture. With optical flow, the belief is about 200 m and
the target's cell climbs from 0.50 to 0.86. Without flow, after a straight
entry, the belief is about 2.7 km and the actual error 5.3 km. The target's
cell stays at 0.52, and a neighboring cell is raised to 0.62 instead. That
is "poor navigation directly degrades search", measured.

**What surprised me**

1. **The spec's Bernoulli per cell does not fit its own sensor.** The 1 km
   footprint against 3 km cells made each look a partial and overlapping
   test of a cell, and a plain Bernoulli piles up false certainty that a cell
   is empty. Sub-cells fix it without changing what the map shows.
2. **"Sigma points are enough" is true only while the belief is smaller
   than the footprint.** Past that, Gauss-Hermite nodes are spaced wider
   than the disk, and the expectation turns into a handful of discrete
   footprints: it doubled the information credited to a detection at 1.5 km.
   The raster convolution is exact in the limit and runs in about 1 ms.
3. **A wide belief was hard to produce.** Any turn while GPS is up
   calibrates heading bias, and flow pins along-track drift, so the first
   three attempts at a "wide" run stayed under 100 m. It took a straight
   entry with no flow. Then the one direction GPS never saw in straight
   flight (airspeed scale against along-track wind) drifted the estimate
   5 km in 15 minutes. That sharpens the N2 finding about scene 1: the orbit
   at the edge matters exactly when flow is unreliable and the agent would
   otherwise enter straight.
4. **Detections can raise entropy.** Lifting a 5% cell toward 20% makes it
   more uncertain, so map entropy is the wrong scoreboard. The demo plots
   the target cell's probability, and information is measured as KL.

## N4. Mission EFE (Dec 18 2026)

**Built**
- `mission/guidance.py`: the 13 primitives, one guidance law each, used by
  both the planner (on the planned mean) and the executor (on the belief).
  `mission/_path.c` is the planner's copy of the path loop in C (4x faster
  decisions in a zone), tested equal to the Python law to 1e-9.
- `mission/rollout.py`: `nav_ekf` batched over plan nodes; equal to it to
  1e-15 with the same linearization points.
- `mission/search_terms.py`: joint information and confirmation
  probability over a plan's looks, per cell (exact up to 12 looks, then
  1024 scrambled-Sobol draws).
- `mission/planner.py`: the tree (up to 2,379 nodes, batched by depth),
  every G term, selection, and the two baselines scored from the same
  evaluations.
- `mission/agent.py`, `sim/mission.py`: the agent (known map and sensor
  outputs only, never truth) and the mission runner.
- `experiments/n4_scenes.py`: the pre-registered protocol; results in
  `documentation/results/n4_scenes.jsonl` and `hypotheses.md`.
- `demos/demo_n4.py`: an hour of `calibrate_edge_noflow`.

**Tests:** 22 new fast tests, all passing (decomposition, independent
recomputation, tier 1, the resolution identity, the 11 r tests, threat
probability, search terms, pymdp, the C port, the truth guard). Tier 2 and
the scene protocol are below.

**The spec's N4 acceptance tests, as amended by sec. 11**

| Test | Result |
|---|---|
| G equals the sum of its terms; decomposition identities | pass, 1e-10 |
| Gaussian IG matches a full EKF on the path, tier 1 (exact) | pass, 1e-8 (measured 1e-15) |
| Tier 2, orbit with GPS, within 20% | pass, +7% |
| Tier 2, Landmark then Orbit in a zone, within 20% | **fail**, +27% to +38% (strict xfail) |
| `calibrate_edge`: the full agent orbits before entry | **fail**, 0/10 with and without flow |
| `calibrate_edge`: certainty-equivalent consequence (11 c) | **fail**, threat and P(fuel short) 0 for both; position error higher for CE in 9/10 |
| `landmark_detour`: the agent detours under its covariance | **fail**, 0/10 with and without flow |
| GPS everywhere, w, b, k known: IG_nav = 0 (11 r) | pass, plus the companion and the linear-vanishing test |
| Discrete search terms match pymdp to 1e-8 | pass against pymdp's formula (1e-15); pymdp itself at 1e-6 because of its exp(-16) log floor |

**Rulings and proposals.** r (calibration-only IG_nav, amended to net)
and s, t, u were ruled before the build. v (value to go), w (IG at a
decision resolution), x (threat quadrature) and y (turn-limited planner
steps) came out of the build and are pending.

**What surprised me**

1. **My premise for summing IG_nav per step was wrong.** I told Daniel the
   per-step and net readings agree within 0.2 nats on (w, b, k). I had
   measured that inside a zone, where those states barely update. With GPS
   and turning, the per-step sum relearned the wind's random walk every
   step, about 2.3 nats per plan, and the first flight swept the base cell
   for 40 minutes. Net it is now (11 r, amended).
2. **Log-det is scale-free all the way down.** After the position fix (11
   r), the same failure reappeared on the wind: once known to 0.03 m/s,
   each orbit re-earned 0.1 to 0.2 nats from the filter's drift allowance,
   and the agent orbited near base for an hour. Information at a decision
   resolution (11 w) is the general fix: I(o; s + eps) is exactly
   (1/2) ln det(P_start + R0)/det(P_end + R0). It makes "physics only where
   it changes a decision" a property of the information term itself.
3. **A 3-primitive horizon cannot see a 60 km map.** The targets were 38
   km away and two of the three agents wandered. The spec says nothing
   past the horizon; V_togo (11 v) is a heuristic and is labelled one.
4. **The agent calibrates by sweeping, not orbiting.** A Sweep's turns with
   GPS calibrate and search at once, so it beats a bare Orbit at base, in
   all 30 runs. The orbit shows up instead inside the zone, right after a
   Landmark fix (7/10 and 9/10): the only way to recover heading bias
   without GPS (sec. 4.3). Nobody wrote that rule. Scene 1 as written does
   not happen; this is the scene the agent actually produces.
5. **The fixtures cannot stage the detour scene.** No decision came within
   4.5 km of a threat edge, and the in-zone sigma stayed under 61 m, even
   without flow, because the agent calibrates before it enters. For C_threat
   to bend a route, the belief must be kilometres wide near a threat. That
   takes a fixture where the agent cannot calibrate first, or a threat on
   the only way in. Designing it is an N5 hypothesis, not a fix here.
6. **Gauss-Hermite is the wrong quadrature for a disk.** 7x7 nodes erred by
   0.15 in P(inside a threat zone); fixed Sobol points err by 0.005 (11 x).
7. **5 s steps blur an orbit.** Averaging 27 deg of heading into one update
   overstated an orbit's information by 16%; closing a step every 10 deg
   brings tier 2 to 7% (11 y). The Landmark-then-Orbit miss is different:
   the planner agrees with a real-rate filter on the planned path, and the
   loss is in flight, where the orbit drifts out of the 2 km fix range.
   Planning on the mean path cannot see that.

8. **The agent dithers, and the reason is economic.** Between minutes 12
   and 18 of the demo it zigzagged along the zone edge: competing plans
   differed by about 0.01 nats. No test caught it. I first said a time cost
   derived from fuel would fix it. Computed, it would not: a minute costs
   only the 100th-best sweep's value, 0.007 nats/min in the fixtures,
   below the 0.05 already set. Proposals z (fuel shadow price plus an
   optional timeliness preference) and aa (a habit prior that commits to
   the current plan) are drafted in model sec. 11, not built.

**Timing (two cores, measured in the protocol).** A decision takes 2.6 to
3.1 s (up to 2,379 rollouts). The batched rollout's small-matrix numpy
overhead is now most of it. An hour of mission is about 30 decisions and 1
to 2 minutes of wall time. A 6 h mission is about 10 to 15 minutes, so N5's
grid (50 seeds x 4 agents x 4 winds) is about 100 core-hours, against the
spec's one hour. N5 must cut this before fixing its grid: the rollout in C,
fewer horizon nodes (beam), or shorter missions.

---

## Before N5: rulings v to aa (Dec 18 2026)

v, w, x, y were accepted as built. z was accepted with both parts (fuel
shadow price, and timeliness with tau = 2 h), and aa as a trial at
commit_bonus 0.4 with gamma 4. z and aa are built, each as its own logged
term (`c_shadow`, `c_timely`; `lnE` in each decision record). With
`time_cost = "constant"` and `commit_bonus = 0`, a 20 min sampled flight
reproduces N4 decision for decision, with identical G. Tests:
`tests/test_n5_rulings.py`.

What surprised me:

1. **The habit prior does not stop the dithering** (sec. 11 ab, pending).
   The zigzag of minutes 12 to 19 survives z and aa. The cause is upstream
   of aa: at gamma 4 the plan posterior spreads over about 1,200 effective
   plans, so the action marginal is nearly flat (median peak 0.12), and
   the action follows the average of each first step's continuations, not
   the best plan. A bonus on one primitive's plans cannot steer that. I had
   argued a 0.1-nat plan-level margin; the decision is not made at the plan
   level. Raising gamma to 64 makes the marginal follow the best plan in
   14/14 decisions of that window. Ruled the same day: gamma 64,
   commit_bonus 6.4. Flown, the zigzag is gone (2 decisions in minutes 9
   to 19, against 14).
6. **The N4 scene result was the flat marginal's.** Re-running the full
   protocol at gamma 64 (70 runs): Landmark then Orbit inside the zone fell
   from 7/10 and 9/10 to 0/10, and the agent never orbits at all. My N4
   note 4 called that orbit emergent behavior; it was produced by a
   selection rule that averaged over continuations. Retracted.
7. **Precision unmasked the threat term.** The landmark detour, which N4
   could not stage, now happens in 6/10 runs with flow and 4/10 without,
   and every detour moves off Landmark when the threat is re-scored at the
   mean. H4.5, N4's one supported prediction, now fails (strict xfail).
   Threat dwell is still 0 everywhere.
2. **The fixtures' prior has two values.** Three hot cells, 397 equal. So
   the shadow price is flat (0.0086 nats/min) until only hot cells are
   left, and the timeliness stake is mostly those three cells. On generated
   maps the price rises about 2x from launch to 85% fuel, as designed.
   Scene 4 (headwind) will need a graded prior to show the price moving.
3. **The baselines can see almost no value on generated maps.** One sweep
   from the prior almost never crosses 0.95, so goal-only and
   certainty-equivalent value cells only through confirmations: their
   100th-best cell is worth 0, and their stake is about 0 in seeds 0 to 4
   (1.7 nats in the fixtures, against 8.2 for the full agent). Their time
   costs are near 0 and they may have nothing to aim for. That is a finding
   about the baselines as specified, and an N5 confound.
4. **The N4 planner tests had been skipping silently.** A module-level
   `pytest.importorskip("pymdp")` skipped all of `test_n4_planner.py` when
   pymdp was absent (120 tests passed, the planner's 20 among the
   unreported). The skip is now inside the one pymdp test. With it fixed
   and the new tests, the fast suite is 151.
5. An integer count of affordable sweeps dropped both rates to 0 a whole
   sweep before the fuel was gone. The count is fractional now.

## N5 setup: rulings ac to af (Dec 18 2026, before any N5 run)

Scene 1 is cut (ac). Every agent now values expected probability mass
found (ad), so the baselines have something to aim at: on seed 0 their
stake went from about 0 to 3.7 nats. Two fixtures were built (ae, af):
`threat_drift` (with its mirror control) and `headwind_fuel_graded`. Their
geometry was checked by dead reckoning, not by flying an agent. The N5
hypotheses H5.1 to H5.5 are in `hypotheses.md`, written before any run.

What surprised me: with U_detect, the certainty-equivalent agent's cell
values became nearly identical to goal-only's (seed 0: 3.72 against 3.72
nats of stake). With no information terms, knowing your position exactly
barely changes what a sweep is worth. Any difference between those two
agents in N5 has to come from risk, not from search, which is what
`threat_drift` is built to show.

## N5 runs: H5.1 to H5.4, the lawnmower, compute (Dec 18 2026)

**H5.1 to H5.3** (40 runs, `n5_scenes.jsonl`): H5.1 and H5.3 supported.
H5.2 is supported in its first clause and not in its second. Results and
reading are in `hypotheses.md`.

What surprised me:

1. **Scene 1 happened, in a fixture built for something else.** With the
   base inside the jammed zone and GPS 1 km south, the full agent:
   1. swept once;
   2. left the zone southward;
   3. orbited on GPS until sigma was about 2 m;
   4. took the Landmark fix;
   5. only then flew north.
   It did this in 20/20 runs (both variants). The certainty-equivalent
   agent never did. Scene 1 was cut this morning (ac); this is for Daniel
   to rule on. I did not design the 1 km gap as a GPS exit.
2. **The full agent's threat avoidance is epistemic, not risk-sensitive.**
   The calibration (GPS orbit, then the Landmark) is driven by IG_nav at
   decisions where the threat is beyond the horizon, so C_threat is about
   0. Calibrated, its truth stays near its belief, and it never comes
   within 600 m of the threat edge. The certainty-equivalent agent flies
   the same believed line uncalibrated and drifts 700 m inside. H5.2's
   "covariance-driven" clause fails 0/10, for this reason.

**Lawnmower baseline** (`mission/lawnmower.py`): the spec's "no model"
agent. Boustrophedon over every cell, rows outward from base, the same
primitives and filter. It turns home at the mean when one more sweep plus
the trip home would break the reserve. A decision is a lookup, so a 5.4 h
mission flies in 14 s.

**Truth log of detections:** the camera records which targets produced a
true detection (`true_targets_detected` in `fly_mission`'s output). It is
never passed to the agent. The random draws are unchanged.

**Compute.** The handoff's guess was wrong: the hot spot was not the
rollout. Profiled over 10 decisions:

| Part | Share before | Change | After |
|---|---|---|---|
| Search-term Monte Carlo (`mc_terms`) | 60% (a third of it V_togo re-valuing 400 cells when the sigma bucket changes) | C port, `mission/_mc.c`. Same estimator and draws. Draws with 0 or 1 detections (most) use precomputed normalisers. 2.2x | 70% of what remains |
| Covariance rollout | 28% | C port, `mission/_rollout.c`. Line for line the numpy equations. 6x (0.83 to 0.13 s per decision) | about 12% |

- **Per decision:** 2.7 s to 1.1 s.
- **Tests:** both C paths are tested against their numpy versions, kept as
  `use_c=False`. `mc_terms` agrees to 1e-9 relative; the rollout to about
  2e-9, which is summation order.
- **Next lever:** fewer Monte Carlo draws or a stratified allocation by
  state weight. That changes the estimator's accuracy, so it is a ruling.
  `search_mc_samples` is `assumed` (256 to 4096).
- **What a run costs:**
  - A full graded-headwind mission (5.3 h simulated) took 7 to 8 min of
    wall time before the ports.
  - The H5.5 grid (60 planning missions) is about 3 core-hours after them.

**Running environments.** A job here dies when the reply ends, and a
foreground command stops at 10 minutes. The laptop's VM kills a job when its
3-minute command returns. Every single mission fits in 10 minutes now, and
the runners resume from their results files, so long protocols run here
in chunks within one turn.

**H5.5 stopped (sec. 11 ag).** The grid showed every planning agent
returning within minutes on generated maps. z charged every plan for time
except Return, which abandons the remaining stake for free. My error: when
building z I noted that Return's flight ends the mission's value and stopped
there, instead of charging the value it gives up. The fixtures hid it (hot
cells at 0.5 outweighed the time cost). A forfeit term is built, on by
default, pending Daniel's ruling. It flies full missions, but to the reserve
line with no buffer (two of four landed 0.1 and 0.2 kg under). H5.1 to H5.4
are unaffected: H5.1 to H5.3 stop before any Return would matter, and
H5.4's hot cells kept both agents out to 5.1 h.

**Ruling ag and H5.6 (Dec 18 2026).** The forfeit on Return was accepted,
with a one-sweep fuel margin. Scene 1 was reinstated as H5.6 and
pre-registered on fresh fixtures before any run. Result: the full agent
steps out of a GPS-denied launch zone to calibrate in 40/40 runs (counting
any exit), at every distance tested; the certainty-equivalent agent never
does. What surprised me: I expected a cutoff by 8 km, and my own measure
nearly reported one. The agent had simply taken the side door. A
pre-registered number can be met by a flawed measure, so it is reported
with the check that exposed it.

**H5.5 (Dec 18 2026): the planners do not out-search a lawnmower.** On 20
generated maps, every planning agent found 15 to 17 of 119 targets; the
lawnmower found 17. Their one clear advantage is threat avoidance, about
25 to 50 times less dwell. The prior is informative (its top 90 cells hold
half the targets), so this is a failure of the search layer. Two failures
are diagnosed, both in `hypotheses.md`: re-sweeping the same few cells,
and wandering when V_togo is flat. What surprised me most: the fixtures
had hidden both. Their 0.5 hot cells give values so far above the
background that any terminal value points the right way. On a graded
prior of about 3x contrast, the planner's arithmetic no longer has a
gradient. Every N4 and N5 fixture result should be read with that in mind.

**After H5.5: ah ruled, ai proposed (Dec 18 2026).** ah (V_togo charges the
promised sweep) helped but did not cure the wandering. Logging V_togo's
target decision by decision showed the cause: the best sweep was net
negative everywhere (about -0.45 nats). My timeliness charge in z priced
time above anything the agent could earn on a 3x-contrast prior. What
surprised me: the re-sweeping and the wandering had the same cause, and the
fixtures could not show it, because a 0.5 hot cell is worth more than any
time charge. Discounting gains instead of charging time (ai) fixes both on
the two seeds tested. Built and on, pending Daniel's ruling. H5.7 (the H5.5
re-run) is pre-registered and waits on it.

**H5.7 (Dec 19 2026).** With ai, every planner found more targets than in
H5.5 (21 to 23 against 15 to 17; lawnmower 17), but none beat the lawnmower
per scenario as predicted, and 57% of the full agent's sweeps were repeats.
The cause is U_detect, my ruling ad: it pays for re-finding a target already
found. The tell was where the agent got stuck. Not on the target's cell, as
I first guessed, but its neighbour in 15/20 runs, where the swath's edge
keeps re-detecting the same target. What surprised me: three fixes in a
row (ag, ah, ai) each removed a real defect and exposed the next one
underneath. Each was hidden by the fixtures' hot cells, and only a run on
generated maps, scored against a written prediction, showed it. Proposal
aj is in sec. 11.

**H5.8 and the end of N5 (Dec 19 2026).** After aj, the planners beat the
lawnmower: 30, 39 and 38 targets against 17, each significant by sign test.
Three of four predictions held; repeats fell from 57% to 30%, short of
<= 20%. What surprised me: the full active-inference agent found the
fewest targets of the three planners. Its information terms buy
calibration and map certainty, which saved it in the threat-drift scene,
but on open search they cost detections. N5 ends with that tension stated,
not resolved.

## N7. 6-DOF dynamics (Dec 20 2026, branch `n7-6dof`)

Built alongside N5's sweep (Daniel's decision, Dec 20). Rulings an to au
were made before any code; av to ax were found while building and were
accepted the same day (model sec. 11).

**Spec acceptance tests.**

| Test | Result |
|---|---|
| 1. Trim at cruise, level, surfaces inside limits | pass: alpha 2.0 deg, elevator -4.7 deg, throttle 0.63 at closure mass; 3.0, -7.6, 0.69 at MTOW; residual 0 |
| 2. Steady coordinated turns: radius and rate within 2%, fuel within 5% | pass: 30 and 45 deg at both masses, radius +0.9 to +1.1%, rate -0.9 to -1.1%, fuel -0.1 to -0.3% |
| 3. Saturation detected and logged | pass: rate and position limits per actuator, with first times |
| 4. Energy conserved in a zero-drag glide | pass: 1e-11 at 0.01 s while trading 480 m for 38 m/s; fourth-order convergence |
| 5. Funnels contain at least 95% of fresh Monte Carlo runs | pass: six maneuvers, closure mass and MTOW, 400 runs each; fresh coverage 0.983 to 0.995 under moderate turbulence, 1.000 under light and calm |
| (R1 finding) 60 deg break turn at cruise and MTOW | pass, on the 6-DOF model: the stall margin binds (2.0 g needed, about 1.9 g allowed) and the aircraft sinks about 100 m; at closure mass the same command holds |

Added beyond the spec's list, each for a boundary N5 taught me to check:
level-trim fuel flow equals the 3-DOF model's (0.01%); one 3-DOF command
sequence flown through both models in a crosswind ends within 3% of
distance flown (a bank-sign or frame error misses by kilometres); the
torque-free rotation and the moment response test the rotational equations
apart from the aerodynamics.

**Each test can fail.** `tools/n7_mutants.py` applies 11 deliberate defects
(Beard-McLain drag, Euler integration, a dropped inertia coupling in two
places, eta counted twice, no rate-limit logging, no sideslip hold, no
stall-margin cap, a 3 deg elevator limit, the funnel radius calibrated on
its own fitting runs, the 3-DOF bank sign unflipped). All are caught. On
the first pass two were not: the torque-free test cannot see the Jxz
moment term (it has no moments), and my MTOW test counted a command
*above* the margin as "binding". Both tests were strengthened.

**Demo:** `python -m demos.demo_n7` writes `figures/n7_demo.png`. The
funnels are built offline by `python -m experiments.n7_funnels` (about
90 s) into `results/n7_funnels.npz` and `.json`.

**What surprised me.**

- My first autopilot, the textbook pitch-attitude altitude hold, diverged
  in a 30 deg bank. In a bank, the elevator also tightens the turn, and
  pitch attitude no longer measures the flight path. Making the elevator a
  load-factor loop fixed it, and that loop is also the reflex level's
  direct path and the natural place to enforce the stall margin (av).
- Holding sideslip at zero does not give the 3-DOF model's turn rate: the
  aileron and rudder deflections a steady turn needs make a side force, and
  the turn comes out 0.9% slow (0.1% with those terms zeroed). Inside the
  tolerance, and kept, but it is a real difference between "coordinated"
  in the two models (ax).
- The 6-DOF aircraft rolls in faster than the 3-DOF model says (90% of a
  45 deg bank in 1.25 s against 2.3 s), and a break turn holds the aileron
  at its limit for about half a second. At MTOW the break turn is a
  descending turn, about 47 m in 10 s. N9's funnels must be computed on a
  mass grid; a closure-mass funnel does not contain the MTOW break turn.
- The funnel's first coverage check came in at 0.94 to 0.98 on fresh runs
  against a 0.99 target. The radius had been calibrated on the runs that
  fit the covariance. Split-conformal calibration fixed it without
  widening anything by hand (aw).

**Not done, as stated limitations:** funnels exist at cruise speed and two
masses only (N9 needs a speed and mass grid); no angular gusts (sized in
sec. 4.1); no microburst cells (N9); inertias do not change with fuel; the
autopilot reads attitude, rates, altitude and sideslip without sensor
error. Merging waits for sweep A run 3's results to be committed.

---

## N5. The spec's sweeps, scored (Dec 21 2026)

**Run.** H5.9 in full: 2,400 missions, 4 agents x 50 seeds x 12 cells
(sweep A, wind; sweep B, zone size and flow dropout). Sweep A's first run
was superseded by ruling al and its second stopped for ruling am, both
before scoring; both stay on record. Results in `hypotheses.md`, H5.9.

**Verdicts.** H5.9-M passed in every cell. H5.9a not supported (no
planner failed in any wind). H5.9b inconclusive in the hardest cell (+0.14
s, CI touching 0) and not supported as a difference in differences. H5.9c
not supported, both parts (wrong sign). The spec's directional N5 test, CE
failing more in high wind, is not met.

**What surprised me.**

- The planners are safe and the lawnmower is not, but the three planners
  are nearly indistinguishable on the outcomes the thesis is about. The
  belief's value does not show at mission scale.
- The clearest difference between planners runs the wrong way: the full
  agent spends about 12 s more per mission inside threat zones than either
  baseline, in almost every cell. Goal-only pays the same threat price and
  dwells less, so the information terms are what make the difference.
- H5.9a had almost no failures to work with: 7 planner failures in 1,800
  missions, all fuel exhaustion, none in the four wind cells. All 7 are in
  sweep B, which flies at 20 m/s throughout, so they say nothing either
  way about wind.

**For N8.** Carry the result forward as the motivation, not as a failure to
hide: the case for belief-aware risk rests on uncertainty large relative to
the hazard, which the tactical level has and the mission level does not.

## N6. Viewer and page (Dec 20 2026, branch `n6-replay`; release waits for sweep B)

**Built.** `interface/replay.py` (schema 1.0: writer, reader, read-only
recorder), `experiments/n6_scenes.py` (the four registered scenes),
`web/` (`replay.html`, `lab.css`, `flight.js`, `scenes.js`),
`demos/demo_n6.py` (page builder), `web/check_replay.py` (the three spec
tests in a browser), `tools/n6_mutants.py`. The exploratory lab is retired
to the commit tagged `n6-exploratory`; only its map drawing and styling
survive.

![N6 page](figures/n6_demo.png)

**Tests.** 50 new tests; 27 deliberate defects, all caught. The number check
reads about 4,700 numbers off the page and matches each with its field,
formatted independently in Python. `same_mission.py` now covers all three
planning agents: IDENTICAL against main.

**What surprised me.**

- Scene 2 did not happen, and the reason is bigger than the scene: the
  landmark detour, N4's one emergent success, fell from 10/20 runs to 4/20
  and nobody had re-run it. Bisected Dec 21: ruling al's revision, a
  guidance change that moved no G term, did it, because the detour is a
  near-tie (within about 0.1 nats). Count margins, not only outcomes
  (`hypotheses.md`, "Landmark detour: what moved it").
- The handoff expected new hooks through the mission and filter code. The
  logs were already there. The whole recorder needed one callback.
- `find` and `holds`, two versions of each scene's condition, disagreed on
  a dry run and exposed a bad definition: a sweep straddling the zone's
  edge counted as leaving to find GPS. Fixed before anything was recorded.
- The number check caught a digit I had not thought of as a number, in a
  fixture's name.
- In scene 1 the full agent's fix costs 20 minutes and 37 kg, because it
  stays out to search. The picture is less flattering than "calibrate, then
  go", and the page says so.

**Not done, as stated limitations:** scenes 5 and 6; the tactical and reflex
streams are defined and empty; the mission level's precision is a constant,
so its trace is a flat line.

**After sweep B (Dec 21).** N5's results went on the page as a section the
number check covers: `experiments/n5_results.py` computes them from the
sweep file into `web/replays/n5_results.json`, stamped with the sweep
file's SHA-256, and a test recomputes them. Two more mutants (a typed-in
result, a result from the wrong cell), both caught. The playback bar steps
aside while the results are on screen.
