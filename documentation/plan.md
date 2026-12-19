# Plan additions beyond the spec

## N6b. Play mode (added Dec 18 2026)

Implemented in the Play tab. See [rules and verification](play.md).

Visitors play the four mission scenes themselves by choosing the agent's
moves, then compare their run with the agents' runs on the same seed.

**Scope**

- **Turn-based play on the four scenes.** The fixtures `calibrate_edge`,
  `landmark_detour`, `reacquire_gps` and `headwind_fuel` are puzzles of 5 to
  15 decisions each. Full 6-hour missions are not playable.
- **The same 13 primitives the mission agent uses**: Transit (8
  directions), Sweep, Orbit, Landmark, Exit, Return. This compares decision
  with decision, not piloting skill with an autopilot. Stick flying is a
  possible later extra.
- **The player sees the belief, not the truth**: position ellipse,
  estimated wind with its uncertainty, search heat map, fuel. The true
  track is revealed at the end.
- **Scored like the agents**: targets confirmed, threat time, fuel reserve.
- **Side by side**: the player's track beside each agent's replay, on the
  same seed, with the same turbulence and the same sensor noise.

**Out of scope**: "what would the agent choose here?" from the player's own
state. That needs the full planner ported to the browser.

**The exception it makes.** In play mode, the page runs a model: the 3-DOF
model, sensors, navigation filter and search map, in JavaScript. To keep
"every number comes from Python" true in spirit, Python exports golden
traces (the inputs and the expected outputs per step) for every fixture.
The browser code must reproduce them to stated tolerances, and the test
suite checks that with node.

**What it asks of N2 to N6 now:**

- Filter and search-map updates stay pure functions of
  (state, inputs, params). `estimation/nav_ekf.py` already is.
- Each seed's noise is exportable: the scenario, turbulence series and
  sensor noise draws.

**Order:** after release 1 (N6), before N7.
