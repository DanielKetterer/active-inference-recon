# Early credit | Does learning come in time to use it?

**Start at K5.** In Flight lab, select **Launch** to see Full head north
and Early credit turn southeast. Select **Compare Early credit** or open
`#early` to compare their arrivals at K17, 36 km north of launch.

| Event | Full | Early credit |
| --- | ---: | ---: |
| First GPS fix | 03:52 | 01:33 |
| Start of K17 sweep | 05:46.7 | 08:20.4 |
| Fuel used by sweep start, approximately | 9.96 kg | 14.58 kg |
| Camera readings by the deadline | 48 | 48 |

Early credit got GPS 139 seconds earlier. Full picked up GPS on the
way north. Both had a tight position estimate before sweeping. The early
fix cost roughly 4.6 kg and delayed the sweep by 153.7 seconds, without
buying an additional sweep. Fuel is interpolated between one-second frames.
The recorded tracks include all turns.

### Why the launch loops disappeared

The original teaching planner could see only three moves ahead. It
could score several low-prior sweeps near START and keep claiming the
value of a distant search without scheduling it. The timing rule alone
did not solve this. The old traces are in `web/traces/three-move/`.

The revised recorder uses the existing clip lengths as explicit search
windows for **all four pilots**. A shortlisted route must finish at least
one sweep within the window or return immediately. The planner checks
fuel including Return, which can extend beyond the recording. The clock
is checked against simulated maneuver durations at each replan. There
is no minimum flight distance, forced departure, or ban on local sweeps.
The 13-minute example has one sweep at K17 or K18. In the 27.5-minute
example all four pilots start searching at L14. Full and Early credit
then sweep K15 and J14. These clips end during Return, so use Play to
compare actual fuel at home. The new search window and longer route
planning changed together. Only comparisons within the same planner
isolate the choice of information reward.

## What changed in Python

The experimental recording key is `full_early`. It runs Full with
`information="before_last_sweep"`. The original `information="all"`
remains the default and the baseline for historical comparisons. Both
versions observe, estimate, sample and replan after every move.

For a plan ending in Orbit → Sweep → Sweep → Return, Early credit rewards
navigation information through the end of the first sweep. It rewards
the first sweep's camera information. It still counts expected detections
and confirmations on both sweeps. If the only remaining plan is Sweep →
Return, the bonus is zero. Readings still update beliefs and can confirm
a target, including on the last sweep.

- `mission/planner.py` sums the navigation log-determinant increments up
  to the start of the last explicit sweep. It evaluates the joint camera
  information of all preceding sweeps using the same search model. A plan
  without a sweep earns zero intrinsic reward. The existing delay discount
  applies to the credited camera gain. Each route still pays for risk.
- `mission/play_planner.py` passes the rule into this scoring step after
  the usual deadline and fuel checks. The candidate generator, return
  logic, mission preferences, gamma, habit strength, camera and 95%
  confirmation threshold are unchanged.
- The same route scorer now serves both timed teaching flights and
  Play. The teaching flights retain the original launch points, sensor
  models and seed. Sensor sequences can diverge after actions differ.
  Play uses time-indexed matched inputs and its original 12 moves.

A later sweep is a proxy for an opportunity to use information. A pilot
might make exactly the same next choice whatever it learns, or use a
reading to improve the return home. The rule cannot measure those effects.
It can also favor adding a low-value final sweep to qualify an earlier one
for credit. This experiment tests a timing rule, not an optimal stopping
policy or the expected value of adapting to every possible observation.

## Full missions

Open **Information cost → Full flights** or `#policy`. Each row below
compares two independently replanning pilots on the original Play inputs.
Only the scoring rule changed. Both used the same draws indexed by sensor
and tick, the same approach and the same sequence of policy random draws.
Different paths can encounter different observations.

| Mission | Full sweeps | Early credit sweeps | Confirmed, Full → Early credit | Fuel at home, kg |
| --- | --- | --- | --- | --- |
| Crosswind crossing | L14, K14, J14 | L14, K15, I13 | J14 → none | 9.30 → 7.13 |
| The landmark detour | L17, K15 | L17, K15 | none → none | 10.47 → 10.47 |
| Search in the dark | L13, J13, J14 | L13, J13, J14 | J13 → J13 | 9.50 → 9.54 |
| The way home | L16, K17 | J16, J15 | none → J16 | 6.90 → 9.41 |

The **Same decision** panel holds the original Full belief, complete
shortlist and prior fixed. It recomputes Early credit on the exact same
Python paths. This separates a change of preference from differences in
flight history or the sampled action.

- On turn 2 at K8 in Search in the dark, Goal-only favors northeast
  (96.73%), Full favors Orbit (55.42%), and Early credit favors west
  (98.73%). Full actually sampled west. The west and Orbit routes receive
  equal camera credit under each rule. West has a larger navigation
  advantage before the last sweep than over the whole trip.
- On turn 6 in Crosswind crossing, Full favors north (88.24%). Early
  credit favors northwest (64.55%). The two leading routes predict similar
  total camera information, but the northwest plan earns more of it before
  its last sweep. On this flight the revised route never covered the target.
- On turn 12 the two versions can still disagree. Early credit now gives
  every route exactly the Goal-only score because there is no later sweep.

## Sensitivity to sensor draws

We selected the two missions where confirmation changed, then ran six
extra pairs per mission. For seeds 1–6 only the ten normal and two uniform
sensor inputs strictly after handover change. Within each pair the inputs
match by tick. No moves are forced. Layout, gust inputs and policy draws
stay fixed. These repeats are separate from the prior one-move experiment.

| Extra pairs | Full confirmations | Early credit confirmations |
| --- | ---: | ---: |
| Crosswind crossing | 4/6 | 0/6 |
| The way home | 0/6 | 3/6 |

All 32 flights across the four original pairs and twelve extra pairs
returned with at least 6.5 kg, no false confirmations and no exposure.
The initial tally was 2/5 each. The selected repeats show sensitivity to
the mission. They do not establish a generally better rule.

## Reproduce

From `python/`, with NumPy, SciPy and a C compiler available, run

```sh
export OPENBLAS_NUM_THREADS=1
python -m demos.play_export
python -m demos.n6_traces
python -m demos.compare_information
python -m demos.demo_n6
python -m pytest -q -m "not slow"
```

The first two commands regenerate all reference recordings. The third
writes `web/play-data/information.json` with outcomes and rescored plans.
Routine HTML builds use the saved recordings. From the repository root
run `node web/check_play.cjs` and `python web/check_replay.py`. The
original `play_comparison.csv` remains tied to its historical three pilots.
