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
