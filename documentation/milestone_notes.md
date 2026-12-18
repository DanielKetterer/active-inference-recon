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
