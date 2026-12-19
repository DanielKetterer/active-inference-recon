# N6 Flight lab and archive review

## Current teaching recordings

The timed search planner supersedes the six original teaching clips described
below. See [Early credit](early-credit.md) for the current eight flights,
first GPS fixes, new decision times and experimental limits. The earlier
teaching records are preserved in `web/traces/three-move/`.

## Original N6 review · What does a fix buy?

The Flight lab opens at 01:35 in a simulated GPS outage. Choose **Before GPS**
to compare Full and Goal-only. Both update their estimates. Full also gives a
plan credit for the uncertainty it expects to resolve. This can lead it to
seek out observations. A useful check is to ask which later action a better
reading could change.

At 01:50 Full briefly regains GPS during a sweep. In the preceding second its
position spread was 126.9 m. With the fix it is 5.0 m, while actual error is
7.8 m. Goal-only first regains GPS at 04:11. At 01:50 Full has burned 3.57 kg
and Goal-only 3.29 kg. The difference includes all their actions to that
point. It cannot isolate the cost of a fix or establish a detection advantage.

The second example follows a search. A camera report may be a false alarm.
Even a negative observation can change the search map. Check the next plan
to see what the aircraft chose after the reading.

## Reading a decision

- The forecast is fixed at the decision time. Movement, fuel and camera
  readings follow the playback clock. In comparison mode both maps use the
  same scale and time. The selected agent controls stepping and auto-pause.
- Position spread is the geometric mean of the two position standard
  deviations. The inset shows a 95% Gaussian region around the estimate.
  Its radius changes independently of the main map. Error is the distance
  from estimate to simulated truth.
- The browser interpolates one-second frames. Before a GPS recovery it holds
  the last estimate until the new sample arrives. Belief at a decision and
  fuel burned since then use the preceding whole-second sample. Camera
  updates use recorded look times.
- Each move is represented by its most probable plan. G is costs minus
  navigation learning, search learning, task gains and an estimate of future
  value. The latter is a planning heuristic. Fuel opportunity cost prices
  search that burning fuel can displace. Delay reduces the value of a late
  discovery. Lower G increases weight for equal prior. Plan weights are
  proportional to `exp(log prior - gamma * G)`. The agent samples a move
  by summing probabilities over plans sharing that first move.
- Full values learning directly. Goal-only accounts for risk under uncertainty
  without that bonus. CE scores at its point estimate. All three learn.

## Source and limits

The six files in `web/traces/` are fresh seed-0 recordings for
`denied_launch_3` and `calibrate_edge` with N5 code. They are separate
from the historical results. The first example differs from H5.6.
The recorder is `python/demos/n6_traces.py`. Normal builds read the
existing JSON. No planner or simulator settings changed.

The Comparison, Sweeps and Decisions views use three archived event and
outcome files at N5 commit `abe554d`. The N5 handoff is a historical snapshot.
The limitations below apply to the archive.

## Disposition of the five N5 questions

1. Preserve the published preferences and show all 20 pairs. The full agent found 30 of 119 targets, goal-only 39 and CE 38. Full won 3, tied 10 and lost 7 against goal-only. The exact two-sided sign test on the 10 non-ties gives p = 0.344. The gap remains inconclusive. The separate synthetic studies of information value support a possible mechanism but cannot identify the cause of these results.
2. Show repeat sweeps explicitly. H5.8c failed its 20% criterion. The breakdown below describes the sequences. Why a planner repeated a cell remains open.
3. Report the calibration cutoff as unknown. H5.6 measured exits through the south edge. At 8 km the full agent exited sideways in all 10 trials. The apparent cutoff is an artifact of the measure. See the post-run check in hypotheses.md. No new experiment is included.
4. Keep H5.4 and H5.6 as fixture findings. The graded headwind and denied launch results have no matching generated-map tests. The H5.8 grid cannot validate those claims.
5. Use H5.8 as the archive entry point and make all runs inspectable. The H5.8 grid supplies final results for 80 runs and sweep order for 60. The separate decision view covers 70 N4 and 40 N5 scene logs. It uses the current N4 protocol rather than the superseded gamma 4 file. The headwind and denied-launch archives use different schemas and are outside this player.

## Reading a repeat

A repeat counts whenever a logged cell occurred earlier in the same run. Split repeats into two disjoint classes. "Same" means the previous logged sweep used the same cell. "Revisit" means one or more different cells were swept in between. Other actions can occur between sweeps in either class. A recorded cell comes from the estimated position at a Sweep decision. It does not identify the true footprint or show whether a repeat was wasteful.

| Planner | Sweeps | Same | Revisit | Repeat rate |
|---|---:|---:|---:|---:|
| Full | 1,023 | 179 | 124 | 29.6% |
| Goal-only | 968 | 216 | 74 | 30.0% |
| CE | 987 | 198 | 82 | 28.4% |

Full seeds 0 and 12 account for 93 of the 303 repeats. Seed 0 has 54 sweeps but only six distinct cells. In contrast, full seed 1 has five repeats and none follow the same cell immediately. The comparison view links every seed, including the four-detection gap on seed 4. The seed 0 shortcut illustrates an extreme, not a typical run. No baseline sweep trace was recorded.

## Evidence limits

- Sweeps advance by index. No interpolated path, intervening decisions, event time or per-step target count is available for H5.8.
- Decision logs show estimated positions, recorded simulation time, selected action probability and the geometric mean of the position ellipse's standard deviations. N4 chooses the mode. N5 samples the marginal. A low probability can therefore appear on an action that was taken.
- The archive lacks the true track, evolving search map, full covariance and per-plan score terms. The page cannot reconstruct the agent's rationale from a chosen probability. N6 release acceptance against the original specification remains open. The specification PDF was absent from this checkout and the N5 upload.
- The Python exporter validates complete seed sets and rejects duplicate runs. It excludes non-finite, unused legacy fields and strictly serializes the embedded data. The browser reads these records without executing the simulation.

## Build and check

From the repository root, run the following commands.

```sh
cd python
python -m demos.demo_n6
python -m pytest -q tests/test_n6.py
```

The standalone page is `python/out/n6/index.html`. Its inputs are local and no server is required. To serve only the generated page for local testing, run `python -m http.server 3000 --bind 127.0.0.1 --directory out/n6` from the python directory. Use the comparison seed buttons to switch into a sweep replay and the planner names to switch agents on the same seed. In Decisions, select a case and seed. Use the range control to step through events with arrow keys, Home and End.

For an optional browser check after building the page, run `python web/check_replay.py` from the repository root with Playwright and Chromium installed. Set `CHROMIUM` to override the executable. This checks the lab at six widths, including a collapsed canvas and hidden-tab recovery, then the archive controls and the end of every sequence at four widths.
