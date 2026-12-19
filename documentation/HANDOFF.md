# Flight lab handoff after N6 and N6b

The Flight lab, Play and timed Python recordings are merged into
[main at 8ea3ac2](https://github.com/DanielKetterer/active-inference-recon/commit/8ea3ac2ce1861c13fd826040d65a3fde60d02012).
The central question is when Full's reward for learning earns back the
time, fuel or search opportunity it costs.

## Open the lab

From the repository root, build the offline page from the saved recordings.

```sh
(cd python && python -m demos.demo_n6)
```

Open `python/out/n6/index.html` in a browser. Select **Information cost**
or append `#cost` to the URL. Start with **Watch the turn** and **Compare
at K17** to connect the forecast to what each aircraft actually did.

## Two decisions worth watching

**Searching the map at 01:20.4.** Full turns northeast and Goal-only
continues north. Full's northeast plan gives up 0.028 nats of mission
value after costs and gains 0.043 nats for learning. The two plans tie
at about 64.2% of the learning reward. Move the slider across that point
to see the ranking change. It rescores two fixed plans before the route
prior and sampling. It does not rerun the flight. After further replanning,
Full starts searching 89.8 seconds later and sweeps three cells. Goal-only
also sweeps K16. The first turn alone cannot explain the whole difference.

**Finding a GPS fix from K5.** Full flies north. Early credit turns
southeast to get GPS sooner. Open `#early` to compare their K17 sweeps.

| Recorded event | Full | Early credit |
|---|---:|---:|
| First GPS fix | 03:52 | 01:33 |
| First sweep at K17 | 05:46.7 | 08:20.4 |
| Fuel used by sweep start | 9.96 kg | 14.58 kg |
| Camera readings | 48 | 48 |

Early credit got GPS 139 seconds sooner. Both pilots had a fix before
searching. The detour cost 153.7 seconds and about 4.62 kg without buying
an extra sweep. A camera reading alone does not establish a detection.

## What changed in Python

The old three-move planner could keep circling near launch while still
counting a distant search in its forecast. The teaching planner now
schedules explicit sweeps inside a 13-minute or 27.5-minute search window,
checks fuel for the trip home and replans after each move. The recordings
end during Return. Fuel at the deadline is not fuel at home.

Full rewards expected navigation and search information. Early credit
(`full_early`) rewards learning only before the last planned sweep. That
sweep still earns detection and confirmation value. Goal-only updates its
beliefs without a separate learning reward. CE scores from a point estimate.

- **Flight lab**, **Information cost**, **Comparison**, **Sweeps** and
  **Decisions** default to the same eight seed-0 recordings in `web/traces/`.
  Open `#comparison`, `#sweeps` or `#decisions` to inspect either lesson.
  The last three views also offer the **N4/N5 archive**. The original
  short-horizon clips remain in `web/traces/three-move/`.
- **Play** (`#play`) has four separate missions with 12 moves after the
  approach. Under **Information cost**, **Play - One move** (`#orbit`)
  examines a single decision and **Play - Full flights** (`#policy`)
  compares independently flown routes. Full and Early credit each
  confirmed 2 of 5 targets across the original four missions. Each had
  a win the other missed. These examples establish no overall winner.

## Rebuilding and checking recordings

For changes to flight behaviour, start with `python/mission/play_planner.py`
and `python/demos/n6_traces.py`. From `python/`, run
`python -m demos.n6_traces` to regenerate the teaching flights, then
`python -m demos.demo_n6` to rebuild the page. The HTML build alone
reuses existing traces.

The browser check covered Play, eight teaching flights and 170 archived
sequences. Run `python web/check_replay.py` from the repository root with
Playwright and Chromium installed. See [Early credit](early-credit.md)
for the full regeneration procedure, [Information cost](information-cost.md)
for the single-decision experiment and [Play](play.md) for mission rules.

## Project background

R1 and N1 through N6b are complete. The remaining roadmap lists N7
(vertical gust), N8 (intruder motion) and N9 (microburst cells). Scenes
5 and 6 get their fixtures with N8 and N9.

The [mathematical model](mathematical_model.md) covers mission scoring in
section 6 and the N5 rulings in section 11. See the [hypotheses](hypotheses.md)
and [milestone notes](milestone_notes.md) for the original experiments.
The following N5 results describe the archived runs.

## N5 results in brief

| Hypothesis | What | Result |
|---|---|---|
| H5.1 | threat_drift: CE drifts into the threat, full does not | supported (6/10 vs 0/10) |
| H5.2 | full avoids it; covariance drives the Landmark | first clause supported; second not (IG_nav drives it; threat beyond horizon) |
| H5.3 | mirror control: no exposure | supported |
| H5.4 | headwind_graded: shadow price rises; no fuel failures | supported (median 9.4x; null holds) |
| H5.5 | generated maps, before ag to aj | planners did not out-search the lawnmower; search-layer defects found |
| H5.6 | scene 1: step out of a GPS-denied launch zone to calibrate | full 40/40, CE 0/40; the cutoff measure (b) met only as written |
| H5.7 | re-run after ah, ai | planners ahead in total, not per scenario; 57% repeats (aj found) |
| **H5.8** | **re-run after aj** | **planners beat the lawnmower** (full 30, goal-only 39, CE 38 vs 17 targets; p = 0.04, 0.002, 0.007); repeats 30% (> 20%, not supported); threat dwell far below the lawnmower's |

The finding to carry forward: in H5.8 the full active-inference agent finds
fewer targets than goal-only and CE (30 against 39 and 38; not significant
at 20 scenarios), and has the most threat dwell of the three. H5.1 and H5.6 show where calibration helps. H5.8 leaves the
effect of rewarding information on open search unresolved.

## Rulings made during N5 (sec. 11; all accepted unless marked)

- v, w, x, y (value to go, IG_nav decision resolution, threat quadrature,
  turn-limited covariance steps): accepted as built.
- z: time cost = fuel shadow price plus timeliness, tau = 2 h.
- aa, ab: habit prior; gamma 64, commit_bonus 6.4 (gamma 4 left the action
  marginal flat and the agent dithered; it also produced N4's in-zone orbit,
  now retracted).
- ac: scene 1 cut, then reinstated the same day as H5.6.
- ad: U_detect (expected probability mass found) for every agent.
- ae, af: fixtures `threat_drift` (+ mirror) and `headwind_fuel_graded`.
- ag: a plan that returns pays the stake it abandons, with one sweep's fuel
  held back as margin.
- ah: V_togo charges the promised sweep its own time.
- ai: timeliness discounts gains by 2^(-t/tau) instead of charging time.
- aj: U_detect counts only mass not yet truly detected (`SearchMap.U`).

## Open N5 research questions

1. **The balance of epistemic and pragmatic value** (H5.8): the full agent
   trails goal-only and CE in targets found. Options include keeping it as
   the archived result, examining pref_detect against the
   information terms (a ruling, then a fresh pre-registered run), or more
   scenarios to resolve the difference. Nothing has been tuned.
2. **Repeat sweeps** remain at about 30% for all planners (H5.8c). Their
   cause has not been diagnosed since aj.
3. **H5.6 follow-up:** the price of calibration (the distance beyond which
   the agent stops stepping out) needs a wider zone and an any-exit
   measure; not yet pre-registered.
4. **H5.4/H5.6 scope:** both use fixtures; generated-map versions were not
   run.

## Reproducing the N5 results

Environment: Python 3 with numpy, scipy, pytest; gcc (the planner's hot
loops compile to `python/mission/_build/` on first use and fall back to
numpy without a compiler, about 2.5x slower); pymdp 0.0.7.1 for one outside
check (`pip install --no-deps inferactively-pymdp==0.0.7.1`; no torch).
Set `OMP_NUM_THREADS=1` when running with several processes.

From `python/`:

| What | Command | Cost (2 cores) |
|---|---|---|
| Fast tests | `python -m pytest -q -m "not slow"` | about 2 min |
| Slow tests | `python -m pytest -q -m slow` | about 10 min |
| N4 scenes | `python -m experiments.n4_scenes 10 2` | about 30 min |
| H5.1 to H5.3 | `python -m experiments.n5_scenes 10 2` | about 10 min |
| H5.4 | `python -m experiments.n5_headwind 10 2` | about 35 min |
| H5.6 | `python -m experiments.n5_denied 10 2` | about 8 min |
| H5.8 grid | `python -m experiments.n5_grid 20 2` | about 2.5 h |
| N5 scene tests | `python -m pytest -q -m scene tests/test_n5_scenes.py tests/test_n5_denied.py` | about 20 min |

- Every runner appends one JSON line per run to
  `documentation/results/*.jsonl` and resumes from that file, so a killed
  run loses only the missions in flight. Delete or move the file to rerun
  from scratch.
- `n5_grid` writes to `n5_grid_h58.jsonl` by default (`N5_GRID_OUT`
  overrides). Earlier grids are kept: `n5_grid.jsonl` (H5.5),
  `n5_grid_h57.jsonl` (H5.7), `n5_grid_invalid_early_return.jsonl` (before
  ag; invalid, kept for the record).
- Missions are deterministic by seed, given the same code. The C and numpy
  paths agree to about 1e-9 relative, which is summation order.
- Settings that reproduce earlier stages: `time_cost="constant"` and
  `commit_bonus=0` reproduce N4's decisions exactly; `detect_new_only=False`,
  `timeliness_mode="rate"`, `togo_charges_sweep=False` and
  `return_forfeit=False` restore the earlier N5 behaviours one at a time.
- A downloadable archive of every output, including the gitignored build
  products, run logs and the scratch analysis scripts, was made at the end
  of N5 (`n5-outputs-2026-12-19.tar.gz`, sent in the chat).

## Working conventions

- Each milestone ends with: tests passing, a demo script, a diagnostic
  figure (look at it before shipping), a README update, and a short note of
  what surprised you.
- Every parameter in `config.py` is marked `public` (cited), `setting`, or
  `assumed` with a range. A test enforces this.
- Hypotheses go in `hypotheses.md` before the run, and are committed
  first. Write each acceptance test so it can fail. A failed prediction is
  reported, not tuned (spec rule 8). When a spec test is wrong, amend it in
  sec. 11 and ask Daniel to rule.
- Generated maps, not fixtures, are the test of search behaviour: the
  fixtures' 0.5 hot cells hid four defects in a row during N5.
- Daniel's style: no em dashes, en dashes or curly quotes; straight quotes
  and hyphens. Push back with full weight. Report failures plainly.

## Historical N5 environments (Dec 19 2026)

- The cloud workspace has 2 cores; a foreground command may run 10
  minutes, and background jobs end when a reply ends. Runners therefore run
  in resumable chunks.
- Daniel's laptop (dell5410, Windows) can be reached through the desktop
  app: a Linux VM with 4 cores, but each command is capped at 3 minutes,
  shorter than one full mission.
