# Handoff: after N5 (Dec 19 2026)

N5 (mission comparison) is complete. **Do not start N6 without Daniel.**
The spec PDF is Daniel's ("Spec: Active inference for GPS-denied
reconnaissance"); attach it again in a new chat.

## Where things stand

- Repo: https://github.com/DanielKetterer/active-inference-recon, branch `main`.
- Done: R1, N1, N2, N3, N4, **N5**.
- Next, in order: **N6** (release 1: the replay page), **N6b** (play mode,
  `documentation/plan.md`), **N7** (vertical gust), **N8** (intruder
  motion), **N9** (microburst cells). Scenes 5 and 6 get their fixtures
  with N8 and N9.
- Every departure from the spec, and its ruling, is in
  `documentation/mathematical_model.md` sec. 11 (a to aj). Treat it as
  binding. Every hypothesis, written before its run, and every result is in
  `documentation/hypotheses.md`. What each milestone built and what
  surprised me is in `documentation/milestone_notes.md`.

## Read first, in this order

1. `README.md`: status, layout, how to run.
2. `documentation/mathematical_model.md`: every equation; sec. 6 is the
   mission EFE; sec. 11 the rulings.
3. `documentation/hypotheses.md`: N4 and N5, predictions and results.
4. `documentation/milestone_notes.md`: the N5 entries explain why the model
   changed six times during N5.
5. `documentation/plan.md`: N6b.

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
at 20 scenarios), and has the most threat dwell of the three. Its epistemic
value pays where calibration matters (H5.1, H5.6), and costs detections in
open search.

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

## Outstanding decisions for Daniel

1. **The balance of epistemic and pragmatic value** (H5.8): the full agent
   trails goal-only and CE in targets found. Options include keeping it as
   the honest result for release 1, examining pref_detect against the
   information terms (a ruling, then a fresh pre-registered run), or more
   scenarios to resolve the difference. Nothing has been tuned.
2. **Repeat sweeps** remain at about 30% for all planners (H5.8c). Their
   cause has not been diagnosed since aj.
3. **H5.6 follow-up:** the price of calibration (the distance beyond which
   the agent stops stepping out) needs a wider zone and an any-exit
   measure; not yet pre-registered.
4. **H5.4/H5.6 scope:** both use fixtures; generated-map versions were not
   run.
5. Before N6: whether the replay page shows N5's comparison, and which
   runs. Do not start N6 without Daniel.

## Reproducing the results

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

## Environments (as of Dec 19 2026)

- The cloud workspace has 2 cores; a foreground command may run 10
  minutes, and background jobs end when a reply ends. Runners therefore run
  in resumable chunks.
- Daniel's laptop (dell5410, Windows) can be reached through the desktop
  app: a Linux VM with 4 cores, but each command is capped at 3 minutes,
  shorter than one full mission.
