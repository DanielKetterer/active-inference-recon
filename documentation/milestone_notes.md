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
