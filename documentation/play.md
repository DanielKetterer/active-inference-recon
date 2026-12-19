# N6b | Play a mission

The Play tab runs locally. The four scenarios use the seed-0 inputs in
`web/play-data/world.json`. Each aircraft flies eight northbound legs from
base before you take over. That puts the search area within reach in a
short game. The elapsed clock starts at handover. Fuel use includes the
approach. All pilots face the same 65 kg budget, 6.5 kg reserve and 12
choices. These are game settings. They do not change the original mission
fixtures or the N5 comparisons.

## What a decision buys

If you are about to scan a promising cell, a better position estimate helps
you work out which patch the camera actually saw. If you are about to head
home through clear air, the same reduction in uncertainty might change
very little. Full gives credit for learning itself. Goal-only can still
benefit when a better estimate reduces risk. CE scores its routes using
the estimated position as a point. Early credit is a version of Full that rewards information only before
the last planned sweep. All four update their beliefs. See the [paired
policy experiment](early-credit.md).

- Transit to an adjacent cell, sweep the current cell, orbit, head toward
  the nearest landmark, exit the current GPS outage or return. The same
  feasibility rules apply to the player and the agents. Sweep follows
  three lanes and can finish in another cell. Camera reports can be wrong.
- The preview follows estimated wind, heading, airspeed and position. It
  projects a move at one-second intervals and prices a straight trip home.
  The dotted route and predicted fixes are estimates. It reads no future
  observations. It does not evaluate the planner's tree from your state.
- The position inset magnifies the 95% Gaussian region. Wind spread is the
  square root of half the trace of world-frame wind covariance. Green
  numbers are percentages, rounded for display. The full precision belief
  determines confirmation. Local storage holds action IDs per scene. A
  reload reconstructs the flight. Restart clears only that scene.
- After choice 12, Return runs automatically if required. A pilot can
  return earlier or run out of fuel. The final table reports actual
  targets in cells at or above 95% final belief, false confirmations, time
  in threat zones and fuel remaining. These separate measures avoid
  inventing a single exchange rate between safety and search success.
  The confirmation count differs from the historical detection total.
  The debrief separates readings within 500 m of a target, genuine
  positive reports and the final belief in each real target cell. Several
  readings can cover one target. A positive report can still leave the
  probability below 95%.
- The true paths and target locations appear in the debrief. Move lists
  for Full, Early credit, Goal-only and CE come from the Python planner sampling on
  these short scenarios. Both maps share one elapsed clock. A completed
  flight stays at its last position. Repeating a scene repeats the hidden
  layout and draws, so later attempts can benefit from memory.

## What does a better fix cost?

Suppose you have two moves left and the most promising square is one
move north. You can fly north and sweep. A detour to a landmark could
tell you exactly where you are, but then you have only one move left.
You can still reach the square. You cannot sweep it. The missed chance
to look is the opportunity cost of that fix.

At each decision, `PlayPlanner` considers each feasible first move and
builds a shortlist of routes from the current belief. It considers nearby
sweeps, promising reachable cells, detours around known threats and early
returns. After a sweep it can extend toward another promising cell. The
shortlist is approximate. Each route includes a simulated flight home.
Automatic Return takes no extra move after choice 12, but it still burns
fuel and can cross a threat. Routes that predict less than 6.5 kg left
are excluded, with immediate Return available in an emergency. Predictions
can be wrong in wind.

The score still includes learning for Full, expected search success,
delay, threat exposure and reserve risk. The short game compares the
searches that fit on each route directly. This replaces the long-mission
estimate of a future sweep, a flat fuel opportunity charge and a penalty
for giving up that future search. The agent samples a plan, flies its
first move and plans again with the new observations. The
[planning check](play-check.md) compares both approaches on the same
four missions.

## Reproducibility

The JavaScript model uses 0.1 s steps, the same 3-DOF aircraft, primitive
guidance, sensor models, eight-state navigation filter and sub-cell search
updates as Python. It uses direct convolution for the wide-belief raster.
Only the four rectangular outage fixtures and their recorded settings are
supported. The browser intentionally contains the hidden data for offline
use. Inspecting page source can spoil the puzzle.

The Python exporter uses the original simulation components in a separate
turn-based harness. Each row of the shared little-endian float32 tape holds
two body-frame Dryden gusts, ten standard normal draws for airspeed, heading,
GPS position and velocity, flow and landmark position, then two uniforms
for flow dropout and camera reports. Draws are indexed by sensor and tick.
A missed reading cannot shift another pilot's noise. Different headings
rotate the same gust differently. The historical event-order random stream
is unchanged.

Run from the repository root with Python dependencies, Node and Playwright
with Chromium installed.

```sh
(cd python && python -m demos.demo_n6 && python -m pytest -q tests/test_n6.py tests/test_play_planner.py)
node web/check_play.cjs
node web/compare_play.cjs
python web/check_replay.py
```

The Node check compares all 365 Python checkpoints across sixteen agent
flights and one scripted flight that exercises Orbit. It checks all 13
moves. Tick, look count and exposure ticks must agree exactly. Absolute
tolerances in model units are 1e-6 for aircraft state and filter mean,
1e-5 for covariance entries and 1e-8 for cell probabilities. The check
also verifies that forecasts leave the flight state unchanged.

Normal builds read the existing files. To deliberately replace the game
references, run `python -m demos.play_export` from `python/`. This takes
several minutes. Use `--resume` only to finish an interrupted export with
unchanged settings. The eight N6 teaching recordings and archive are separate.
