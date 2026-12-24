# Mathematical model, R1 draft (before any simulation code)

Status: **R1, reviewed Dec 18 2026.** Each equation here is what the code
will implement. Section 11 lists where this model departs from the spec, and
why. Daniel accepted every proposal there as written. All information quantities are in nats.
"Surprise" means -ln p(o). G is "lower is better".

Parameters are named as `group.field` in `python/config.py`. Each one is
`public` (cited), `setting` (a scenario choice the spec states) or `assumed`
(chosen here, with a sweep range). Derived quantities come from
`config.derived()` and are never free parameters.

---

## 0. Frames and symbols

- World: x east, y north, heading psi counter-clockwise from east.
- Body (planar levels): x forward, y left. The 6-DOF model uses NED/FRD
  internally and converts at its boundary.
- Hidden sensor errors: psi_meas = psi + b, V_meas = (1 + k) V.
- R(a) is the 2-D rotation by a. N(x; m, P) is a Gaussian density.
- Kept distinct everywhere (spec rule 7): true state `s`, estimate `m`,
  covariance `P`, VFE `F`, EFE `G`, policy probability `q(pi)`, precision
  `pi_l`, prediction error (innovation) `nu`.

---

## 1. The three generative models

| Level | Hidden state | Observations | Actions | Period / horizon | Belief form |
|---|---|---|---|---|---|
| Mission | position, wind, b, k; target in each of 400 cells | GPS, flow, landmark fixes, camera | 13 primitives | 30 s to 3 min / 3 primitives | EKF (6) + 400 Bernoulli |
| Tactical | each intruder's position, velocity, intent mode | traffic sensor | 7 segment types, held about 10 s | 1.5 s / 3 segments | one IMM per intruder |
| Reflex | conflict within T_h; shear ahead | track predictions, air-data residuals | 6 maneuvers | 20 ms / one step | small discrete beliefs |

All three run the same two computations: perception minimizes F, and
action minimizes G.

---

## 2. Perception: variational free energy

    F[q] = KL[q(s) || p(s)] - E_q[ln p(o | s)] = KL[q || p(s | o)] - ln p(o)

- **Gaussian (navigation, the IMM's mode filters).** Carried over from the
  maze (`gaussian_vfe`, `gaussian_surprise`). At the Kalman posterior,
  F = -ln N(nu; 0, H P H^T + R). This is exact for the linearized model.
  The sequential updates within one step sum to -ln p(all of that step's
  measurements).
- **Bernoulli (search cells, shear belief).** Per cell, q = Bern(p'), prior
  Bern(p), likelihood l(o | present), l(o | absent):

      F_cell = KL[Bern(p') || Bern(p)] - [p' ln l(o|1) + (1 - p') ln l(o|0)]

  Bayes gives F_cell = -ln(p l(o|1) + (1 - p) l(o|0)). Cells are independent,
  so F_map is the sum of these (N3 test, 1e-10).
- **IMM (N8).** The IMM merges its mode-conditioned Gaussians each step,
  which is an approximation. Its F is defined against its own merged
  one-step prior, where F = surprise holds exactly. Against the true
  switching posterior it does not hold. So the N8 comparison with
  brute-force mode-sequence enumeration is a tolerance test (stated in N8),
  not a 1e-8 identity.

---

## 3. Aircraft

### 3.1 3-DOF guidance model (N1)

State [x, y, V, psi, phi, m_fuel]. Commands phi_c and V_c are clipped to
`limits`:

    xdot   = V cos psi + w_x         ydot = V sin psi + w_y
    psidot = g tan phi / V
    phidot = (phi_c - phi) / tau_phi     Vdot = (V_c - V) / tau_V
    mdot_fuel = -bsfc * P_req / eta_prop

    P_req = q S V (C_D_p + k_i C_L^2),   C_L = n m g / (q S),
    q = rho V^2 / 2,   n = 1 / cos phi,   k_i = 1 / (pi e AR)

The minimum airspeed is stall_margin * V_stall / sqrt(cos phi), with
V_stall = sqrt(2 m g / (rho S C_L,max)). Wind w is the steady vector plus
Dryden turbulence (sec. 4.1). The air-relative turn radius is
V^2 / (g tan phi). Over the ground, the track is a trochoid (N1 tests both).

### 3.2 Drag closure (a finding)

With the Aerosonde's C_D_p = 0.043, the public numbers do not close. Level
flight at the public 240 KTAS would need more than 1.5x the power available
at mission altitude (`test_aerosonde_drag_cannot_reach_public_max_speed`).
So every Aerosonde coefficient is kept **except** C_D_p, which is solved from
public data plus three stated assumptions:

    P_max sigma^n eta_prop = q S V_max (C_D_p + k_i C_L^2)   at V_max = 240 KTAS

The assumptions are n (lapse exponent), eta_prop and the closure mass. The
result at 20,000 ft is C_D_p = 0.0193. Cruise at 230 mph then takes 63% of
available power, and L/D at cruise is 17.7. Over the altitude range
15,000 to 25,000 ft, C_D_p moves only from 0.0188 to 0.0196.

### 3.3 Altitude and wind shear (ruled: approach)

The mission level flies at a fixed altitude, 20,000 ft by default (the
tactical level adds height in N8, ruling bg, sec. 3.5). An Oseguera-Bowles microburst's horizontal outflow lives in the
lowest few hundred meters. Aloft, only the downdraft core remains. Two
honest options:

- **approach (default):** cells sit on the low-altitude approach to base, at
  the end of the Return primitive. This is where wind shear is discussed in
  the public literature.
- **aloft:** cells are downdraft cores at mission altitude. The F-factor
  reduces to about -w_h / V, and the scene becomes a sinking-air escape, not
  a shear escape.

**The cell (N9, `world/microburst.py`).** With r from the axis, z above ground:

    u_r = (lambda R^2 / 2r) (1 - e^{-(r/R)^2}) (e^{-z/z*} - e^{-z/eps})
    w   = -lambda e^{-(r/R)^2} [ z* (1 - e^{-z/z*}) - eps (1 - e^{-z/eps}) ]

z*/eps = 12.5 is the paper's own constant (ruling cq). It puts the strongest
outflow at r = 1.121 R, z = 0.22 z*, with u_max = 0.2357 lambda R. Tests check
those three figures and that the field conserves mass.

**What a cell does to this aircraft (measured on the 6-DOF model, still air,
closure mass, 1.3 stall speed, 3 degree path crossing the core at 80 m).** The
table gives the lowest airspeed over stall speed; the stall margin is 1.2.

| Strongest outflow | F over 1 km | No escape | 1500 m before the core | 1000 m | 500 m | 250 m |
|---|---|---|---|---|---|---|
| 15 m/s | 0.16 | 1.22 | 1.37 | 1.33 | 1.25 | 1.22 |
| 20 m/s | 0.21 | **1.18** | 1.33 | 1.27 | **1.196** | **1.18** |
| 25 m/s | 0.26 | **1.15** | 1.27 | 1.21 | **1.13** | **1.13** |

The aircraft never reached the ground. At low altitude it has a lot of spare
power (about 0.3 of its weight in thrust margin, against 0.03 at mission
altitude), so what a cell takes is the stall margin, and that is the loss N9
counts (ruling cr). An escape helps only if it starts before the core. In level
flight with airspeed held, cells up to F = 0.2 did not use up the margin.

### 3.4 6-DOF model (N7, as built)

This is the Beard-McLain rigid-body model with quaternion attitude, in NED
position and FRD body axes (`aircraft/dynamics6dof.py`), batched over runs
so that a single flight and a 400-run funnel use the same code. Forces and
moments come from the coefficient set in `config.Aero`, with three
departures ruled before any code (sec. 11 an to ap):

- **Drag (an):** C_D = C_D_p + k_i C_L^2 on the *total* C_L (angle of
  attack, pitch rate and elevator), the 3-DOF polar. Beard-McLain's polar on
  the angle-of-attack lift plus a linear elevator-drag term differs from it
  by 3.9% at cruise trim at closure mass and 5.4% at MTOW, which would have
  used up the 5% fuel-flow tolerance on a modeling choice. Through stall,
  drag follows the linear lift (as in Beard-McLain), so it rises.
- **Stall (ao):** the lift blend's centre alpha0 is derived so the peak of
  C_L(alpha) is C_L_max = 1.40: alpha0 = 15.9 deg, peak at 13.1 deg.
  Beard-McLain's 27 deg let lift pass C_L_max by more than 0.5.
- **Thrust (ap):** T = throttle P_thrust / max(V_a, va_floor), where
  P_thrust = P_max sigma^n eta_prop is `derived()["power_available"]`. This
  section first wrote a second factor eta_prop, which would have made
  thrust 20% low. Fuel flow = throttle P_thrust / eta_prop * bsfc, the
  3-DOF fuel model.

Wind enters through the air-relative velocity,
V_a,b = v_b - (R^T w_ned + gust_b), so gusts make real force and moment
disturbances through alpha and beta. Actuators are first-order servos
(servo_tau) with position and rate limits; the throttle uses the same form
with its own rate limit. Every step records, per run and actuator, time at
the position limit, time rate-limited and the first time of each
(`SaturationLog`). Integration is RK4 at `sim.dt_6dof` = 0.01 s with the
quaternion renormalized after each step (sec. 11 as); the zero-drag energy
test holds to 1e-11 and the error falls about 19x per halved step.
Inertias are the scaled values (Jx = 17,190, Jy = 23,666, Jz = 36,677,
Jxz = 2,510 kg m^2), held fixed as fuel burns; mass is not.

At cruise and mission altitude the model trims at alpha 2.0 deg, elevator
-4.7 deg, throttle 0.63 (closure mass) and 3.0, -7.6, 0.69 (MTOW), and
level-trim fuel flow equals the 3-DOF model's to 0.01%.

**Autopilot (`aircraft/autopilot.py`; sec. 11 ar, av).** Successive loop
closure, gains from the model's own transfer-function coefficients at the
design point (cruise, closure mass), scheduled with dynamic pressure:

    roll       da = kp (phi_c - phi) - kd p + ki int(e_phi)   (integral only
               within roll_int_band of the target)
    sideslip   dr = -kb beta - kbi int(beta) + kyd (r - r_washout)
    load       elevator tracks a normal load factor n_c: the alpha that
               gives n_c from the lift model, plus an integral on n error;
               static elevator from moment balance at that alpha; PD on
               alpha and pitch rate from the short-period transfer function
    altitude   n_c = (1 + hdd_c / g) / (cos phi cos theta),
               hdd_c = wn^2 e_h - 2 zeta wn hdot + ki int(e_h)
    pitch hold n_c turning the flight path toward theta_c
    airspeed   throttle PI on low-passed measured airspeed (1 + k) V_a

n_c is limited to [0, load_factor_max] and to the stall margin:
C_L <= C_L_max / stall_margin^2 at the current dynamic pressure and mass.
The 3-DOF commands (bank, airspeed) map to {phi: -phi_c, V, h}
(`from_3dof`): the 3-DOF heading runs counter-clockwise, so its positive
bank is a left turn and FRD's is a right turn. A test flies one command
sequence through both models in a crosswind and requires the tracks to
meet.

**Emergency repertoire (`aircraft/maneuvers.py`; sec. 11 aq).** Continue;
break left and right (full power, altitude hold, bank as far as the stall
margin allows, capped at bank_max); pull up (full power, wings level,
pitch toward 25 deg, which flies the maximum load factor the margin allows
until near it); descend (pitch -8 deg, airspeed held); wind-shear escape
(full power, wings level, pitch 15 deg). Each funnel (sec. 11 aw) is built
from 400 Monte Carlo runs at one mass and speed under moderate turbulence:
3 s of turbulent Continue, then 10 s of the maneuver, positions in the
start-heading frame. Half the runs fit a mean and covariance per 0.25 s
sample; the other half set one simultaneous Mahalanobis radius at their
99th percentile.

Consequences to carry into N9, measured on this model:

- The roll mode is fast (about 0.19 s). With the autopilot, a 45 deg bank
  is 90% reached in 1.25 s (the 3-DOF lag takes 2.3 s), and a break turn
  holds the aileron at its limit for about 0.5 s. The "slow escape" comes
  from turn rate (5.5 deg/s at 103 m/s and 45 deg), not roll-in.
- At MTOW and cruise, a 60 deg level turn needs about 2.0 g against about
  1.9 g inside the stall margin, and about 118% of available power. Flown
  with altitude hold at full power, the margin binds and the aircraft
  sinks about 100 m before speed builds. The break turn at MTOW therefore
  sinks about 47 m in 10 s; at closure mass it holds within about 8 m.
- Funnels depend on mass: a closure-mass funnel does not contain the MTOW
  break turn (test). N9 needs funnels on a mass (and speed) grid.

### 3.5 3-DOF model with height (N8, ruling bg)

`aircraft/guidance_height.py` uses the point-mass equations below. Horizontal
wind adds to x' and y' as in sec. 3.1.

    x' = V cos(gamma) cos(psi)      y' = V cos(gamma) sin(psi)
    h' = V sin(gamma)
    V' = (T - D) / m - g sin(gamma)            T <= P_thrust / V
    gamma' = (g / V) (n cos(phi) - cos(gamma))
    psi'   = g n sin(phi) / (V cos(gamma))

D is the sec. 3.2 polar at lift n m g; n is limited by the load factor and
the stall margin, throttle to [0, 1]. In level flight at mission altitude
with the altitude loop at rest, the code calls sec. 3.1 directly, preserving
its speed lag and fuel convention. Mission flight still uses N1 alone.

For a height change, the sec. 3.4 altitude PID uses gamma in place of pitch.
The load increment above a level turn follows a first-order lag with time
constant 2 zeta_pitch / wn_pitch + servo_tau. The speed loop requests
level-turn thrust plus the sec. 3.1 speed correction. Actual lift sets drag,
actual throttle sets fuel flow, and density and power vary with height.
Carry the full `HeightState` between segments, including the integrated
height error and load increment. The height command is absolute, in metres.

Reference flights measured on the 6-DOF model at 20,000 ft from
cruise (103 m/s), closure mass and MTOW:

| Maneuver | Height after 10 s | Past 150 m at | Lowest airspeed in 30 s |
|---|---|---|---|
| step +150 m | 131, 128 m | 14.9, 15.2 s | 92, 91 m/s |
| step +200 m | 171, 163 m | 8.4, 9.0 s | 88, 86 m/s |
| step -200 m | -164, -164 m | 8.9, 8.9 s | speeds up to 114 m/s |
| +200 m in each of 3 segments | 171, 163 m | 8.4, 9.0 s | **63, 65 m/s** |

- The climb is a loan against airspeed: at constant airspeed the aircraft
  climbs only 3.4 or 2.3 m/s.
- **Climbs do not stack.** `GuidanceWithHeight.step` raises `InfeasibleFlight`
  before returning a state below the bank-, mass- and density-dependent
  v_min or above v_max_tas. Discard that branch before scoring. For the
  repeated climb it rejects the step at 24.3 s at closure mass and 17.4 s
  at MTOW. The 6-DOF reference can cross the margin earlier.

`tests/test_n8_height.py` flies both models at both masses. For single steps
the test allows 6 m of height error and 1 m/s of speed error throughout
30 s. The 200 m climbs cross 150 m at 8.5 and 9.0 s and the descents at
8.9 s for both masses (0.3 s tolerance). The +150 m command approaches
the threshold slowly and crosses at 16.2 and 16.6 s (1.5 s tolerance).
The repeated-climb test allows 1.5 s between the models' margin crossings.
These tolerances describe simulator agreement, not a safety guarantee.

---

## 4. Environment and sensors

### 4.1 Wind

The total wind is a steady vector plus Dryden turbulence, using the
MIL-F-8785C forms with L_u = L_v = L_w = 1750 ft:

    H_u(s) = s_u sqrt(2 L / (pi V)) / (1 + (L/V) s)
    H_v(s) = s_v sqrt(L / (pi V)) (1 + sqrt(3) (L/V) s) / (1 + (L/V) s)^2

H_w has the same form as H_v. The intensities come from Figure 7 at
mission altitude: light (1e-2) is 1.11 m/s and moderate (1e-3) is 2.22 m/s.

**N7 (sec. 11 at).** The 6-DOF model takes u, v and w gusts in body axes
(`world/gust3d.py`, which reuses `wind.py`'s filters without editing it),
one independent gust state per run, started stationary. Angular gust
components are left out. Their size, from the MIL-F-8785C p_g form as
given in secondary sources (which differ by up to 2x in variance
normalization): under moderate turbulence sigma_p is about 0.028 rad/s,
an rms rolling moment of 1.9% of aileron authority, half the 3.8% that the
kept sideslip gust makes. The decision they would change is funnel width;
at this share the roll loop rejects them.
The filters are discretized exactly (zero-order hold on the state-space
form), so the N1 spectrum test checks physics, not integration error.

### 4.2 Sensor models

The models are as in the spec table. The camera report for a look is
`detect` or `miss`, with P(detect | target in the true footprint) = 0.85 and
0.02 otherwise. The footprint is a swath (`sensors.camera_swath`, 1 km
assumed, so that a racetrack covers a 3 km cell in about 2.5 min).

### 4.3 What each sensor can see (a finding)

Linearize the navigation model (sec. 5.1) and stack H_t Phi_t along a path.
This gives the observable rank of the calibration states (w_x, w_y, b, k),
checked in `tests/test_r1_observability.py`:

| Measurement | Straight | One orbit |
|---|---|---|
| GPS ground velocity (world frame) | 2 of 4 | **4 of 4** |
| Optical flow (body frame) | 2 of 4 | **3 of 4, at any wind** |
| Position fixes, with position states | 4 of 6 | **6 of 6** |
| GPS velocity **and** flow (found in N2) | **3 of 4: b is seen** | 4 of 4 |

Why flow can never see b: it is the ground velocity in the body frame,

    flow = [V_hat, 0] + R(b - psi_meas) w

which depends on b and w only through R(b) w. Raising b and rotating the
wind estimate by the same angle the other way leaves every flow reading
unchanged, at every heading. That direction is unobservable to flow for
any path and any wind. It still matters: a heading-bias error rotates the
dead-reckoned track, about V * db of cross-track drift
(1.8 m/s per degree at cruise, 5.4 m/s at the full 3 deg).

Consequences, which are the point of the mission level:

- **Calibrating at the edge needs GPS.** An orbit with GPS velocity makes all
  four observable. Inside the zone, an orbit with flow alone recovers wind
  speed and k, but never b.
- **Inside a zone, only landmark fixes correct heading**, and only across a
  turn. A single fix resets position but leaves b where it was. A Landmark
  followed by an Orbit (radius 1.08 km at 45 deg, so it stays within the
  2 km fix range) observes everything. The planner can find that sequence
  with no new primitive.
- The spec's sentence "bias and scale error turn with the aircraft and the
  wind stays fixed to the ground" is true for world-frame cues (GPS,
  landmarks) and false for flow. The page should say which.
- **Found in N2:** GPS and flow together fix b in straight flight. GPS gives
  the ground velocity in the world frame and flow gives it in the body
  frame, and the angle between the two is b. What stays hidden is the
  airspeed scale k against the along-track wind. Along-track drift depends
  only on their sum, which flow measures, so with flow available the orbit
  at the edge buys little (sec. 11 n).

### 4.4 Search attribution (N3, as built)

A look at the true pose s covers the footprint A(s), a disk of radius
r = swath/2. A target sits uniformly within its sub-cell (sec. 5.2). The
agent knows only N(m, P), so for sub-cell j:

    f_j = E_{s ~ N(m, P)} [ |A(s) n j| / |j| ]

The overlap areas are exact, in closed form: `world/geometry.py`. The
expectation is taken one of two ways, depending on the belief's narrowest
axis:

- **sigma_min < 150 m:** 9x9 Gauss-Hermite over the aircraft's position.
- **wider:** a raster. The probability that the aircraft was within r of a
  point x is the Gaussian's pixel masses convolved (FFT) with the disk's
  exact pixel overlaps. f_j is that probability averaged over the
  sub-cell, on a grid of spacing about sigma_min / 3.

Gauss-Hermite alone fails once the belief is wider than the footprint (sec.
11 p). Both routes match a quasi-Monte Carlo over positions to within 1%
of the largest f, in the tests. The channel for sub-cell j is:

    P(detect | target in j) = f_j Pd + (1 - f_j) Pfa,   P(detect | no target) = Pfa

A look that missed a target's ground is treated as reporting on empty
ground. That is the cells-are-independent approximation, and it is stated
on the page.

---

## 5. Beliefs

### 5.1 Navigation EKF (N2, as built)

The state has eight entries: m = [x, y, w'_x, w'_y, b, k, g'_x, g'_y].

- The first six are the spec's six navigation states.
- The last two are the gust (sec. 11 j).
- The wind and gust are held in the heading sensor's frame:
  w' = R(b) w, g' = R(b) g (sec. 11 k).

Write u = u(psi_meas) and u_perp = u_perp(psi_meas). The ground velocity in
that frame is

    vg' = V_hat u + w' + g',   V_hat = V_meas / (1 + k)

Prediction over dt, using air data and heading averaged over the interval:

    [x, y] += dt R(-b) vg'
    g'     <- a g',   a = exp(-dt / T_g),   T_g = 0.75 L / V
    w', b, k: random walks (nav.wind_std, nav.bias_rw, nav.scale_rw)

The non-zero Jacobian entries:

    d[x,y]/dw' = d[x,y]/dg' = dt R(-b)
    d[x,y]/db  = dt (dR(-b)/db) vg'
    d[x,y]/dk  = -dt V_meas / (1 + k)^2 R(-b) u
    dg'/dg'    = a I

Measurements:

- **GPS position** and **landmark:** z = [x, y].
- **GPS velocity:** z = R(-b) vg'. It sees b through R(-b).
- **Flow:** z = R(-psi_meas) vg'. It contains no b at all.

The prediction h uses this instant's air data and heading. The Jacobian,
and the input-noise term added to R, use the previous interval's average
(sec. 11 l). Every Jacobian matches central differences to 1e-6, in the
tests.

**Free energy:** every update reports F, complexity, accuracy and surprise.
F equals the surprise to about 1e-14 on every update of a full flight.

**Consistency over 50 seeds:** the filter is never overconfident, which is
the ruled acceptance criterion. It is conservative by about 15 to 20%: ANEES
is about 4.9 for 6 states, against a two-sided band of 5.4 to 6.7 (sec. 11 m).

### 5.2 Search map (N3, as built)

Each cell holds a categorical over K^2 + 1 states: no target, or the target
in sub-cell j (K = 6, so 500 m sub-cells). This is sec. 11 o. The cell's
Bernoulli probability is p_c = sum_j q_j, and it is what the map shows. The
intel prior is spread evenly over a cell's sub-cells.

A look updates every touched cell by exact Bayes over its states. The look's
free energy is the sum over touched cells of the categorical VFE. A cell's
F equals its surprise -ln p(o), and the code's VFE agrees with the
carried-over `discrete_vfe` to 1e-12. Cells the look cannot have touched
are skipped: their likelihood is flat, so the update leaves them unchanged.

The information gained by an update is measured as sum_c KL[posterior_c ||
prior_c]. Entropy reduction is the wrong measure here: a detection that
lifts a 5% cell toward 20% raises its entropy, even though it carries
information. The expected information of a planned look is the mutual
information I(o; cells). It equals the KL averaged over both outcomes, to
1e-9 in the tests, and it is the IG_search term of sec. 6.

### 5.3 Traffic and its IMM (N8, as built)

Each intruder has state [x, y, z, v_x, v_y, v_z]. There are four modes:
constant velocity, coordinated turn left at +omega_0, coordinated turn
right at -omega_0, and a climb or descent mode with v_z driven. The truth
switches modes as a Markov chain with a minimum dwell. The IMM's transition
matrix is the one-step equivalent of that chain, with the dwell
approximated by the expected sojourn. Association is gated nearest-neighbor.

**As built (`estimation/traffic_imm.py`, parameters in `config.Traffic`).** A
return (range, bearing, elevation) becomes a position with its linearized
covariance, so each mode is linear and Gaussian and the IMM's only
approximation is its merging. Vertical speed is a first-order Gauss-Markov
process in every mode, 0.5 m/s wide in the level modes and 8 m/s in the
climb-or-descend mode, which covers both signs. The agent's heading
uncertainty is added to the bearing's. Its position uncertainty is not: it
moves the aircraft and every track together, and separation keeps none of it.
An unclaimed return starts a track (the sensor has no false alarms); a track
with no return for 20 s is dropped, and is carried on prediction until then.

**Traffic truth (`world/traffic.py`, `config.Encounters`).** An intruder holds
an intent for 20 s plus an exponential remainder (mean 40 s in all), then
switches to another at random. Turns are 3 deg/s, climbs and descents 10 m/s
with a 3 s lag. Wind on traffic is left out.

**The encounter set (bx).** One intruder per seed, drawn by rejection
relative to an aircraft holding course at cruise. Kept if:

- it starts in view, and no intent loses separation in the first 20 s;
- between 0.375 and 0.625 of the intents, held for 60 s, would lose
  separation (climb and descend count half each): as near a coin flip on
  intent as five futures allow (bk);
- **forced or free (bs):** the aircraft turns away from the intruder's side at
  standard bank for 30 s while the intruder flies straight. If the intruder
  leaves the +/-110 deg field of regard on the way, the encounter is forced.
  Even seeds are forced, odd seeds free.

**Several intruders at once (ck).** The scored encounter set keeps bx's intruder
as the first of each seed, with its forced or free label, and adds one or two
more (even odds), each drawn by the same rules with either label. Each alone
hangs on its own intent. Dodging one may lead into another, which one intruder
cannot test. In 98 of the 100 seeds labelled free a companion is forced, so the
label no longer splits the set by whether looking away is a choice (cl). Separation is lost if it is lost with any of them.

**The ordinary set (bz, diagnostic).** The same generator without the
loss-share rule: whatever starts in view with no loss in the first 20 s. In
55% of its encounters no held intent would lose separation, and an aircraft
holding course loses it in 18%, against 0% and 49% in the encounter set. So
it asks what the encounter set cannot: how much an agent dodges when nothing
was going to happen.

**Traffic by region (by, cj).** The area is 3 x 3 regions of 20 km. Four,
drawn by seed, are busy: 24 encounters per hour flown there, against 1
elsewhere, which is also the mission level's prior mean. (Three at 12 until
the first pilot.) Arrivals come from
the same generator, at most 3 intruders live at once.

**What it gives** (`python -m demos.demo_n8_traffic`, 200 encounters, aircraft
holding course):

- Separation is lost in 49% (forced 55%, free 43%). With ck's two or three
  intruders at once, 82%.
- Tracker on this traffic, whose dwell and climb lag its model lacks: median
  position error 40 m, mean normalized square 3.17 against 3 for an exact
  model, a single track 98% of the time.
- The top intent's probability averages 0.40 at 10 s, 0.74 at 20 s and 0.76 at
  30 s; it is at least 0.9 in 24% of encounters at 30 s.
- Free encounters start within about 20 deg of the nose, forced ones mostly
  off to a side. So the halves differ in geometry as well as in the label.

**How fast intent settles** (`tools/n8_measurements.py intent`: one held
intent, still observer, 100 seeds; share whose probability reaches 0.9
within 30 s):

| True intent | 2 km | 4 km | 8 km | Median time |
|---|---|---|---|---|
| left or right turn | 100% | 99 to 100% | 96 to 97% | 13 to 18 s |
| climb or descend, 10 m/s | 78% | 40% | 7% | 15 s, 56 s, over 60 s |
| straight | 4% | 0% | 0% | over 60 s |

A straight intruder almost never settles: the climb mode also allows a
vertical speed near 0, and 1 deg of elevation noise cannot rule it out.

### 5.4 Hazard beliefs (N9)

As built in N9, batch 1 (`reflex/conflict.py`, `reflex/shear.py`).

**Conflict.** For each maneuver a,

    P_conf(a) = 1 - prod_i [ 1 - sum_m mu_{i,m} P(intruder i enters the reflex
                volume within T_h | m now, a) ]

"The reflex volume" is horizontal < 670 m (2,200 ft) **and** vertical < 137 m
(450 ft), and T_h = 10 s (ruling cp). The tactical level keeps 2 km x 150 m.

Why a smaller volume: the spec's detected trigger fires at 1.5 km, already
inside the tactical 2 km, and no maneuver covers 2 km in 10 s. Time a maneuver
needs, from the N7 funnels (mean less two standard deviations):

| To get clear of | Climb, closure mass / MTOW | Descend | Sideways |
|---|---|---|---|
| near mid-air collision, 152 x 30 m | 3.25 / 3.75 s | 4.25 s | 6.0 / 6.25 s |
| **reflex volume, 670 x 137 m** | 7.0 / 8.0 s | over 10 s | over 10 s |
| tactical volume, 2,000 x 150 m | 7.25 / 8.25 s | over 10 s | over 10 s |

A 1.5 km trigger leaves 8.3 s before the reflex volume at 100 m/s closing,
5.5 s at 150 and 4.2 s at 200. Against near mid-air collision alone it leaves 6.7 s
at 200 m/s, enough for a climb, and inferring early would buy nothing.

- 200 futures per intent and track, drawn from the tracker's Gaussian for that
  intent and moved by the tracker's own motion model, **switching included**
  (ruling cs; this section first held the intent fixed for the ten seconds).
- Common random numbers across maneuvers, and the same draws for the life of a
  track, so P moves only when the belief or the aircraft does.
- The aircraft's own path is its funnel, moved to its position and track.
  Continue holds the present turn and climb rates.
- Free energy lives in the tracker: F at the intent posterior is the surprise.

**Shear.** Two states: no cell on this approach, or one. "One" is spread over a
grid of cell centres (every 50 m), strengths (5 to 30 m/s) and radii (700, 1000,
1400 m). The evidence is the two residuals of flight at the air-data rate:

    airspeed   ground speed along the path - airspeed       = tailwind + constant
    energy     hdot + V a / g - V (T - D) / (m g)           = updraft + constant

Their rates are the spec's airspeed-rate and specific-energy-rate residuals. The
levels carry the same information, with the constants (steady wind, airspeed
scale error, drag-model error) unknown, and need no differencing of noise.

Turbulence stays correlated for about ten seconds, so each channel is whitened by
a Kalman filter on [constant, Dryden gust states]. Its gains are the same for
every cell, so one filter serves the whole grid and the belief is exact for the
model: it equals the joint Gaussian density of the full history (test), and F at
the posterior is the surprise.

    P_shear = sum of q over cells for which, within T_h, the next kilometre
              averages F = (dW_x/dt)/g - w_h/V at or above 0.105

W_x is the tailwind (positive), w_h the vertical wind (positive up). The 0.105
level and the 1 km average are the public NASA and FAA figures (ruling cq).

**Detected triggers** (`reflex/triggers.py`) hold no belief: an intruder measured
inside 1.5 km and nearer than in the sweep before, or airspeed averaged over a
second more than 3 m/s under the approach speed.

**Detected against inferred, shear, on the belief's own model** (20 m/s cell, 20
approaches, light turbulence): the belief crosses the engage level 714 m before
the core (median; 10 to 90%: 222 to 1,297). The airspeed limit is crossed 142 m
**after** it (63 to 217 m after).

Left out, stated: cells off the path's centreline (a cell to one side looks like a
weaker one), more than one cell, and any effect of turbulence strength being
unknown.

---

## 6. Mission level: expected free energy

For a sequence pi of 3 primitives, rolled forward on the **belief**:

1. The mean follows the planned path under the mean wind. P is propagated
   through prediction and through the update for every measurement the
   path would get, at `mission.covariance_step` (5 s). This is exact for
   the linearized model, because the update of P does not depend on the
   measured values.
2. Camera looks update the search map in expectation.
3. Risk is evaluated under the predicted belief.

    G(pi) = - IG_nav - IG_search - U_confirm - V_togo
            + C_threat + C_fuel + C_shadow + C_timely + C_time

| Term | Formula |
|---|---|
| IG_nav | (1/2) ln det P_cal,start / P_cal,end over the plan, on the calibration block (w', b, k) only (sec. 11 r, amended) |
| IG_search | sum over touched cells of I(cell state; all of the plan's looks on that cell), Monte Carlo with common random numbers (sec. 11 s) |
| U_confirm | pref_confirm * E[# cells whose p' crosses 0.95], from the same samples (sec. 11 s) |
| C_threat | threat price at the agent's own stake (sec. 9) * integral of P(inside any threat zone) dt; P from 256 fixed scrambled-Sobol normal points on N(m_t, P_xy,t) (sec. 11 x) |
| C_fuel | fuel-shortfall price (sec. 9) * P(fuel needed to return + reserve > fuel left); the need is computed per wind sigma point, with ground speed V_g = w.u + sqrt(V^2 - (w x u)^2) along the return track. Plus (cn) the reserve price * E[clip((need + reserve - left) / reserve, 0, 1)], over the same Gaussian need |
| V_togo | best one-cell sweep value reachable past the horizon with fuel to return, minus the straight trip at the decision's time-cost rate; 0 after Return (sec. 11 v). A terminal value, not EFE |
| C_shadow | lambda * fuel burned by the plan's non-Return primitives. lambda = v_ceil(n) / (cell_sweep_time * ff): the value rate of the marginal sweep the remaining fuel affords, per kg (sec. 11 z) |
| C_timely | (ln 2 / tau) * S * duration of the non-Return primitives, S = v_1 + ... + v_floor(n) + frac(n) v_ceil(n) (sec. 11 z). A stated preference; tau = 2 h |
| C_time | cost_time_per_min * duration, only with `time_cost = "constant"` (N4); 0 by default |

Here n = (fuel left - reserve - fuel to fly straight home) / ff / cell_sweep_time
is the fractional number of sweeps still affordable, and v_1 >= v_2 >= ... are
the mode's one-sweep cell values (the same values V_togo uses), so each
agent prices time in its own currency. Both rates are fixed per decision.
Return is not charged: its fuel is the reserved fuel home, and it ends the
mission's value.

The decomposition identities hold to 1e-10 (N4). Section 11 r restates the
"GPS everywhere" test (it supersedes 11 b).

Information pays twice: once directly through IG_nav, and again through
C_threat and C_fuel, which are evaluated under the predicted covariance.
Under 11 r, position information pays only the second way.

**Selection:** q(pi) proportional to E(pi) exp(-gamma G(pi)) (sec. 11 aa),
with ln E = `commit_bonus` for plans that begin with the previous plan's next
primitive and 0 otherwise. The previous plan is the most probable plan that
begins with the action taken. G is untouched; ln E is logged beside it. The
first primitive is sampled from the action marginal. Prefix sharing cuts the work: 13 + 169 + 2,197
nodes, so 2,379 primitive rollouts per decision instead of 6,591.

**Baselines, from the same evaluations:**

- goal-only: drops IG_nav and IG_search, keeps risk under P
- certainty-equivalent: sets P = 0 for scoring. IG is then 0, and the risks
  become indicators at the mean.
- lawnmower: no model

---

## 7. Tactical level (N8)

Plans are 3 segments of about 10 s, drawn from {continue, left/right at
standard or steep bank, climb/descend 200 m (ruling bh), slow/fast}.

    G = 0.6 (A + S) * P_LOS + deviation(cross-track, along-track; allowance)
        + fuel_extra - I(mode; next returns)

The intent information gain is the mutual information between the mode and
the next returns along the plan. It is estimated with 64 fixed samples per
mode (common random numbers). It is **exactly 0** when the plan puts the
intruder outside the field of regard or out of range, because the "no
return" outcome is then the same under every mode. That is the N8 test.

The price of a loss of separation is the shared table's (sec. 9).

**Elevation (sec. 11 bl).** The sensor also measures elevation with the
bearing's 1 deg noise. Range and bearing alone say nothing direct about z.

**As built (`tactical/`, `sim/encounter.py`; rulings ca to cf).**

*Plans (ca).* Nine primitives, three segments, 729 plans less those the model
of sec. 3.5 refuses. "Continue" flies the mission's path and rejoins it when
off it. Each other primitive changes one thing: bank, height or speed. Climb
and descend are fixed levels 200 m either side of mission altitude, so
repeating one holds it and climbs cannot stack. Flight step 0.5 s.

*Costs (cb).* Deviation is the mean over the horizon of (distance off the path
/ 1,500 m)^2 + (height off it / 400 m)^2. Along-track distance is measured from
where the path would have taken the aircraft from here, so past dodges are
sunk. Fuel is drag work plus the path distance left to fly, never below that
of `continue`. Two earlier versions had a free lunch: charging fuel burned
made descending and slowing look cheap, and crediting speed made speeding up
look cheap, because sec. 3.5 keeps N1's convention of not charging for it.

*Risk.* 200 sampled futures per track, switching intent as the tracker believes
they do; the most-likely-intent agent holds its likeliest intent instead, with
the same uncertainty about position and speed. A sample already inside the
separation counts the share of the horizon it stays there.

*Information (cc).* Each intent is taken as held. The returns of a stretch are
pooled into one look at the last second the intruder is likely in view: two
looks in the first segment, one in each later one. Finding nothing is evidence
too, where intents disagree about it. Checked against simulated returns run
through one Kalman filter per intent, 48 plans in 6 states: correlation 0.93,
mean error 0.12 nats, worst 0.37, and within 0.06 when the intruder stays in
view. The first version took one look at the end of each segment and missed
most of what a plan sees before losing sight (0.22 nats against 0.60).

*Choice (cd).* The plan with the least G. A plan that changes the primitive
being flown must be 0.1 nats better, or near ties swap at every decision. The
rule-based agent turns away at standard bank inside 5 km while closing.

**What the information term does not do.** It adds up what a plan learns in 30 s
and does not care when. "Turn away now, look back later" earns nearly as much
as watching (0.99 of a possible 1.37 nats in the case checked), and the next
decision may put the look off again. Nothing in G says why knowing sooner
helps, because the planner does not predict that its later choices will use
what it learns.

**The tracker's approximation hardly matters to the planner** (in place of bw;
`tools/n8_belief_check.py`, 90 decisions, 30 pilot encounters). On a
near-exact belief the first action differs in 11 of 90. Judged on that belief,
the tracker's choice gives up 0.011 nats on average and 0.17 at worst.

---

## 8. Reflex level and arbitration (N9)

`reflex/controller.py`, `reflex/funnels.py`. One look-up per tick, no planning.

    pi_reflex = pi_0 + kappa max(0, ln P_hazard - ln theta)
    engage     when pi_reflex > pi_tactical and some maneuver beats going on
    maneuver   argmin_a G(a) = price P(hazard | a) - ln E(a)
    release    when P_hazard < release_ratio x (the engaging level) and nothing
               is detected

The price is the one shared price of losing the aircraft (30 nats, sec. 9). E is
a habit of 3 nats on Continue, so a maneuver has to lower P by 0.1 or more. A
detected hazard counts as P = 1.

**Ruled: constant, called a threshold.** With pi_mission and pi_tactical constant, as the
spec implies, "most confident level flies" is exactly a threshold rule. The
reflex takes over when

    ln P_hazard > ln theta + (pi_tactical - pi_0) / kappa

which is P > 0.37 at theta = 0.05. So the precision language adds nothing yet. It
earns its place if the tactical precision tracks the tactical level's own
confidence, for example pi_tactical = pi_T0 + ln max_pi q_T(pi). Then a confused
tactical level hands over earlier, and that becomes testable as an extra
ablation. The build uses constant precisions, which matches the spec, and the
page calls the rule a threshold. The confidence-tracking version stays available
as a later ablation.

**What P_hazard is, for traffic.** The smaller of two: P if the aircraft holds its
present turn and climb, and P if it levels off. A turn the tactical level can
simply stop is not an emergency. While a maneuver flies, only levelling off
counts: that is what handing back starts with.

**Chatter, and what stops it** (each found by flying, ruling cw).
First, engaging and releasing are judged by the same P. Second, a detected hazard
is not released while it is still detected. Third, within T_h of handing back a
detection alone does not re-engage; P must pass the engaging level again. Fourth,
it does not hand back while the traffic is still coming (to pass within T_h and
within 2 km). Fifth, a maneuver that has flown to the end of its funnel, T_h, with
the hazard still there is followed by another look-up, levelling off included,
within the same activation.

**Airspeed.** A climb is a loan against airspeed. Climbs end, and are not offered, once
airspeed is within 6 m/s of the stall margin (67 m/s at mission altitude and closure
mass), and cruise speed is won back afterwards. Before this rule the pilot's longest
climbs fell to 62 m/s; with it the lowest is above the margin.

**The look-up knows the state it starts in (ruling cv).** N7's funnels start from
level flight. In the pilot the reflex often took over during a tactical turn or
climb, chose from funnels that were wrong by up to 119 m at 5 s, and sometimes
broke a dodge that was working. The grid is now mass x airspeed x starting bank
(0, 45 deg, left by mirroring) x starting climb rate (-24.5, -0.9, 15.5 m/s), 128
flights each, interpolated. On 8 fresh states off the grid the mean path is
within 1 to 26 m at 5 s, where level-start funnels are off by 5 to 119 m
(`documentation/results/n9_funnels.json`).

**Wind shear.** The aircraft can go on or fly the shear escape. For every cell the
belief holds, every distance from its core and seven heights,
`experiments/n9_shear_table.py` flew both on the 6-DOF model in still air and kept
the lowest airspeed over stall speed. G uses the chance that this falls under the
1.2 margin, with gusts as a normal spread around the table. If no escape helps
any more, G says go on, and the reflex does nothing.

**Agents.** They share the tracker, beliefs, look-ups, maneuver choice and release.
*Full* triggers on inferred or detected hazards, *detection-only* on detected ones,
*no reflex* never. The detection-only agent is therefore a strong baseline: once
triggered, it chooses as well as the full one.

**Hazard events (ruling cu, `world/hazards.py`).** With traffic in view from half a
minute out, the tactical level alone let 0 of 32 hazards into the reflex volume. So
an event is traffic *first picked up late*: `onset` seconds before it would enter
the volume on a held course. It holds one of the four intents, aims at the inner
half of the volume and closes at 150 m/s or more. Passing traffic, drawn the same
way, never comes inside, and reacting to it is a false activation. For wind shear an
event is an approach with a cell of 17 to 28 m/s, or with none or a weak one.

**Pilot (Dec 23; seeds 90000 to 90015, never scored;
`documentation/results/n9_pilot.jsonl`).** 16 sets of traffic, each picked up at four
times, and 16 approaches. Hazards that got through:

| Picked up before entry | No reflex | Detection-only | Full |
|---|---|---|---|
| 6 s | 11 of 16 | 11 | 11 |
| 8 s | 7 | 7 | 5 |
| 10 s | 5 | 3 | 2 |
| 12 s | 5 | 2 | 0 |
| Wind shear | 16 of 16 | 15 | 4 |

Passing traffic (32 flights each) set off detection-only 2 times and full 3; calm or
weak approaches (16) never. The full agent engaged twice in 1 of 64 hazard flights,
when the tactical level steered back toward the traffic. The pilot shaped the rules
above, so it is evidence that the test can tell the agents apart, not a result.

**The encounter (`sim/reflex_flight.py`, `sim/approach.py`).** The 6-DOF aircraft and
its N7 autopilot fly throughout. The tactical level is N8's full agent. While the reflex is engaged tactical commands are ignored and the
tracks go on updating; on release the tactical level decides at once.

---

## 9. Coupling

**The shared cost table (sec. 11 be, bm; `config.Hazards`, `hazard_price`).**
Every level prices a hazard as P(loss) x (A + S). A = 50 nats is the aircraft.
S is the planner's stake (sec. 6), the value of the sweeps its fuel still
affords. One function turns the table into nats, so two levels cannot price
the same event differently.

| Hazard | Price (nats) | At S = 0 | Used by |
|---|---|---|---|
| a minute inside a threat zone | 0.04 (A + S) | 2 | mission (C_threat, cell values) |
| a loss of separation | 0.6 (A + S) | 30 | tactical (N8, not built yet) |
| landing short of the reserve | A | 50 | mission (C_fuel) |
| the reserve used up on landing (cn) | A x share used | 50 x share | mission (C_fuel) |

- Fuel shortfall carries no stake: S is what the remaining fuel can still
  buy, and in that event it buys nothing.
- **S is computed once (bm).** S sets the threat price, and the threat price
  lowers the cell values S is made of, so strictly S solves a fixed point.
  Instead S comes from cells charged at S = 0, and that S then prices
  threats everywhere: in plans, in V_togo and in the shadow price. Against
  the fixed point, over 20 maps, 3 fuel levels and 3 agents (180 cases), S is
  too high by at most 0.14 nats or 0.9%, which moves the threat price by
  under 0.006 nats/min.
- Each agent uses its own S (ruling bq), as it already does for time. Full's
  is the largest, since it also values information, so full pays slightly
  more per minute of threat than goal-only.
- `hazards.pricing = "flat"` restores the prices N4 to N6 flew with. The
  recorded experiments ask for it by name (`config.release1_config`).

**Messages between levels:**

- **Encounter cost per region:** Gamma(a, b) over the encounter rate
  lambda. After n encounters in exposure time T, the posterior is
  Gamma(a + n, b + T). The expected avoidance cost for crossing a region for
  time t is E[lambda] t c_avoid = (a + n)/(b + T) * t * c_avoid. The mission
  level adds this to C_time-like terms on every plan that crosses the
  region.
  **As built (cg; `tactical/link.py`, `sim/traffic.py`).** Regions are
  those of sec. 5.3. c_avoid is the mean deviation and fuel of the encounters
  met (prior: one encounter of 1 nat) plus the chance that an encounter ends
  in a loss of separation (Beta, prior 5% worth 20 encounters) times the
  price of one (ci). The term is `c_encounter`, in every plan
  and, as for threats (am), in the value of cells beyond the horizon.
  - *Down:* the path is the mission's current primitive flown ahead 60 s on the
    belief, with its wind estimate; also the stake and the fuel price of the
    last decision. It is frozen while the tactical level is engaged.
  - *Engaging:* the tactical planner runs only when keeping to the path risks
    at least 1% chance of losing separation. The mission level flies again
    once that risk is gone and the aircraft is back within 300 m of the path.
  - *Up:* an encounter counts at a track's third return. Tracks within 120 s of
    each other are one meeting, which counts its largest number of tracks at
    once, so an intruder lost and found is not counted twice (23 met, 24
    counted in a 6.5 h pilot flight). Its bill is the deviation and fuel flown,
    priced as the planner prices them, plus the price of a loss of separation
    times the agent's own peak probability of being in one.
  - *Left out:* jumps of the position estimate do not move the tracks with it,
    and the bill has no price for lost time.
- **Activation report (N9, `reflex/regions.py`):** region, cause, maneuver, seconds
  engaged, seconds too steeply banked for optical flow, and the cost of the
  flight (deviation and fuel, priced as the tactical level prices them). It also
  carries the reflex's own highest P(conflict) of the meeting, which is how the
  levels above learn whether the traffic was a hazard. Passing traffic is
  reported too, or the share below could only rise. The navigation covariance
  itself is not in it: the 6-DOF encounters carry no navigation filter.
- **Threshold by region (N9, ruling cy).** Per region, a Beta belief about the
  *share* of traffic met there that is a hazard, h, from those reports. Traffic
  density does not belong here: with a track in view, how many others there are
  says nothing about this one. The reflex's P is worked out at even prior odds,
  so the region multiplies the odds by h / (1 - h), and

      logit(level_region) = logit(0.37) - ln[ h / (1 - h) ]

  kept between 0.1 and 0.9. theta follows from the level by the rule of sec. 8.
  Low where traffic has meant trouble, high where it has not, and unchanged
  where nothing has been met.
- **Deviation allowance:** a function of fuel margin, tight below
  `mission.fuel_reserve` * 2 and loose above. As built: all of it while the
  fuel left after flying home is at least twice the reserve, shrinking in
  proportion below that, to a quarter at least.

---

## 10. Scenario budget: one aircraft's share (ruled)

A 3 km cell takes about 220 s to sweep. That was measured in the N1 demo:
three lanes with run-outs and 45 deg turns. R1 had guessed 150 s.
Searching 70% of 400 cells (the spec's calm-air budget) is then about 17 h
of sweeping alone, about 620k 3-DOF steps at 10 Hz. The spec's compute
estimate assumes a 90-minute mission (54k steps), about 11x fewer.

| coverage_fraction | Sweep time | 3-DOF steps |
|---|---|---|
| 0.25 (ruled) | 6.1 h | 220k |
| 0.50 | 12.2 h | 440k |
| 0.70 (spec) | 17.1 h | 616k |

Any fraction below 1 still makes headwinds bind. Ruling: in practice an
area like this is covered on time by several aircraft, so the model flies
one vehicle and `coverage_fraction` is that vehicle's share. It is 0.25 by
default. The real cost per decision gets measured in N4 before the N5 grid
is fixed. The page says that the other aircraft are not modeled.

---

## 11. Departures from the spec (all accepted Dec 18 2026)

| # | Spec says | Problem | Proposal |
|---|---|---|---|
| a | N2: after one orbit with flow only, the wind-bias covariance shrinks 10x | b is unobservable to flow on every path (sec. 4.3) | Test that the rotation direction stays at its prior under flow only. Test the 10x shrink with GPS velocity at the edge, and with landmark fixes across a turn |
| b | N4: with wind known and GPS everywhere, nav IG is 0 for every plan | GPS still shrinks position covariance at every update; b and k are still unknown | With w, b and k known and fixed, the 6-state IG equals a 2-state position-only filter's IG on the same path, to 1e-8 |
| c | N4: the certainty-equivalent agent does not orbit | True by construction (its IG is 0), so it cannot fail | Keep the full agent's half. Replace the CE half with its consequence on the same fixture: higher P(fuel short) or more threat exposure |
| d | Aerosonde set, all coefficients | The drag doesn't close with public speed and power | Derive C_D_p (sec. 3.2); keep the rest |
| e | Wind-shear cells, aircraft at fixed altitude | Outflow is a low-altitude phenomenon | "approach" scope by default (sec. 3.3) |
| f | 70% coverage; 90-minute compute estimate | These differ by about 8x | coverage 0.25 by default, measured in N4 (sec. 10) |
| g | "Orbit about 1 min at a standard bank" | At cruise, 1 min needs about 46 deg; 30 deg takes 114 s | orbit_bank = 45 deg |
| h | Precision arbitration | Equivalent to a threshold while the upper precisions are constant | Constant by default; offer confidence-tracking pi_tactical (sec. 8) |
| i | IMM, "F equals surprise" in the free energy accounting | Exact only against the IMM's own merged prior | State it; the N8 enumeration test uses a tolerance |

### Added in N2

| # | Spec says | Problem | What N2 did |
|---|---|---|---|
| j | a 6-state EKF | With gusts treated as white noise, the filter was 3x overconfident in wind with 1 Hz GPS velocity, or 1.5x conservative in position if velocity was thinned out | Added 2 gust states (first-order Gauss-Markov). The spec's 6 states are scored as their marginal |
| k | wind as world-frame states | Flow-only flight gave b 500x spurious information over 10 min, because Jacobians re-linearized at a moving wind estimate (the classic EKF spurious-observability failure) | Hold the wind in the heading sensor's frame, where flow cannot involve b by construction. `wind_world()` converts back |
| l | (implementation) | Linearizing at the same noisy air-data sample that sits in the innovation biased k by about 0.03 per 100 s | Linearize at the previous interval's averaged inputs; tested |
| m | average NEES within the 95% band | The filter is conservative by about 15 to 20%. Its gust model is first order in the world frame, while the truth's lateral Dryden gust is second order in the body frame | **Ruled Dec 18 2026:** the criterion is "never overconfident". A regression guard fails if the conservatism passes 25% |
| n | scene 1, calibrate at the edge | With flow available, b calibrates in straight flight and k does not matter for position. In the fixture, the orbit lowers in-zone sigma only from 59 m to 55 m (73 m to 63 m without flow) | **Flag for N4:** the scene may not happen on short transits. Where it will: long stays in a zone with flow dropouts. Report, do not tune (rule 8) |

### Added in N3

| # | Spec says | Problem | What N3 did |
|---|---|---|---|
| o | a Bernoulli per cell | A 1 km footprint covers at most 9% of a 3 km cell, and successive looks overlap. A per-cell Bernoulli counts every look as a fresh test of the whole cell. After 50 misses over the same ground it drops a 0.30 cell below 0.05, while the honest answer is 0.27, because only the ground seen is ruled out | A categorical per cell over "no target" or one of 36 sub-cells. The map still shows the cell's Bernoulli. Still 400 independent cells |
| p | "sigma points over position are enough" | They are not once the belief is wider than the footprint. At 1.5 km, 9x9 Gauss-Hermite overstates the information in a detection about 2x (0.123 nats against 0.064), because its nodes see a few discrete disks | Gauss-Hermite below 150 m, an FFT raster above. Both are within 1% of a quasi-Monte Carlo |
| q | scene 1 (refines n) | A wide belief takes a straight entry with no flow. Any turn with GPS calibrates b, and flow fixes along-track drift. With a straight entry and no flow, the unobservable airspeed-scale and along-wind pair drifts the dead-reckoned position 5 km in 15 min | Scene 1 happens when flow is unreliable and the agent would otherwise enter straight. Then the orbit, or any turn while GPS is still up, is worth its fuel. N4's planner sees this through the predicted covariance |

### Added in N4 (ruled Dec 18 2026, before any planner code)

| # | Spec says | Problem | Ruling |
|---|---|---|---|
| r | IG_nav = (1/2) ln det P_before / P_after over the navigation belief | Position log-det is scale-free and swamps every other term. Two minutes inside a zone move the x-y log-det by about 6 nats (sigma 1.8 m to 35 m), against pref_confirm 3 nats and threat 2 nats/min. Read per step, a round trip in and out of a zone earns about +6 nats for relearning its own drift. Read net, entering any zone costs about -6 nats before risk is counted. Over the same 2 minutes, (w, b, k) move 0.05 to 0.17 nats | **IG_nav counts only the calibration states (w', b, k)**, net over the plan: (1/2) ln det P_cal,start / P_cal,end. *Amended in N4, same day:* the ruling first summed per step, on my claim that the two readings agree within 0.2 nats for these states. That was measured inside a zone, where (w, b, k) barely update. With GPS and turning, the per-step sum keeps relearning the wind's random walk and paid about 2.3 nats per plan indefinitely: the first flight swept the base cell for 40 minutes. The net reading is about 0 at the GPS steady state. The per-step sum is still logged as a diagnostic. Position earns its value instrumentally, through C_threat, C_fuel and IG_search, which all use the predicted P. log det is invariant under w' = R(b) w, so (w', b, k) and (w, b, k) give the same number. **Supersedes 11 b:** the test becomes "with w, b, k known, IG_nav is 0 for every plan, to 1e-8", plus a companion that fails if it is 0 when b and k are unknown |
| s | sweep looks "update the search map in expectation"; U_confirm "exact over the binomial outcomes" | A Sweep is about 44 looks at 5 s on overlapping ground. Summing per-look information against an unchanged map counts the same ground again (the failure 11 o fixed in the filter). Exact joint information needs 2^44 outcomes. Sub-cells make the looks' likelihoods unequal, so the outcomes are not binomial | Per touched cell, I(cell state; all of the plan's looks on that cell) and P(the cell crosses 0.95) by Monte Carlo with fixed common random numbers (`mission.search_mc_samples`). Coverage per look comes from calm-air sweep templates (`mission/search_terms.py`), one per approach direction and per position-sigma bucket (isotropic, sigma = geometric mean of the predicted P_xy at the sweep's midpoint). Reports are per cell, as in N3. Results are cached until the cell's belief changes. Tests: matches exact enumeration for up to 12 looks; never exceeds the sum of per-look information; one look matches `SearchMap.expected_information` |
| t | scene 1 (calibrate at the edge) | 11 n and 11 q: the scene needs unreliable flow | Fixture variants `calibrate_edge_noflow` and `landmark_detour_noflow` (flow dropout 0.5, a value in the spec's own sweep) are added now, before any planner run. Predictions for both originals and both variants are in `hypotheses.md`, also written before any run. The landmark variant extends the scene 1 ruling by the same reasoning (a wide belief needs unreliable flow) |
| u | N4 tests | Three tests as written cannot fail or cannot pass | (1) The Gaussian IG test has two tiers. **Exact (1e-8):** the planner's batched rollout against `nav_ekf.predict` and `update` fed the same linearization points and measurement counts. **Tolerance (20%, fixed before measuring):** against the per-update sum of a real filter on a simulated flight of the plan. (2) "The full agent detours when the direct route's threat exposure exceeds the detour's cost" is true of any G minimizer. Testable form: the agent takes Landmark, and re-scoring with C_threat at the mean moves the choice off it. (3) pymdp applies log softmax to C, so U_confirm = `calc_expected_utility` + logsumexp(C), with C = [pref on detections that would cross 0.95, 0]. The offset is stated in the test. (4) pymdp 0.0.7.1 floors its log arguments at exp(-16), which alone makes a 2.3e-7 difference, so the 1e-8 check is against pymdp's formula without the floor (agrees to 1e-15), with pymdp itself checked at 1e-6 |

### Found while building N4 (ruled Dec 18 2026: v, w, x, y accepted as built)

| # | Spec says | Problem | Proposal, as built |
|---|---|---|---|
| v | horizon 3 primitives; nothing past it | 3 primitives reach about 9 km; the hot cells of `calibrate_edge` are 38 km from base. Goal-only and certainty-equivalent saw zero value everywhere and wandered | **V_togo**, a separately logged pragmatic term at each plan's end: the best one-cell sweep value reachable with fuel to return, minus the time cost of the straight trip (mean wind), 0 after Return; cells the plan already sweeps are excluded. Each agent scores it its own way (full: IG + confirmations; goal-only: confirmations; certainty-equivalent: confirmations at a known position). It ignores threat zones in transit; in-horizon C_threat still routes. A receding-horizon terminal value, not EFE. `mission.value_to_go = False` is the ablation |
| w | IG_nav as a log-det ratio | Even on (w, b, k) alone, log-det is scale-free. Once the wind is known to about 0.03 m/s, the filter's small random-walk allowance (wind_std 0.1 m/s) doubles its variance every few minutes, and every orbit "learns" 0.1 to 0.2 nats again. The second flight orbited near base for an hour. Knowing the wind to 0.03 instead of 0.05 m/s changes no decision (spec principle 4) | **Information at a decision resolution**: IG_nav = I(observations; s_cal + eps), eps ~ N(0, R0), which is exactly (1/2) ln det (P_start + R0) / det (P_end + R0). R0 is derived from one physical setting: calibration errors that would move the dead-reckoned position by `ig_drift_resolution` (250 m) over `ig_dwell` (20 min). That gives wind 0.21 m/s, bias 0.12 deg, scale 0.20%. With R0 the agent calibrates, then leaves |

| x | (model sec. 6) P(inside a threat zone) by 7x7 Gauss-Hermite | Gauss-Hermite is built for smooth integrands. On the disk's edge it erred by up to 0.15 against a 400k-sample Monte Carlo (15x15 by up to 0.11), which the N4 test caught | 256 fixed scrambled-Sobol normal points (common random numbers), max error 0.005 in the same cases; beliefs more than 6 sigma from every edge are decided without sampling. The spec allows "sigma points or a fine quadrature", so this follows the spec and corrects only the model text |

| y | (model sec. 6) P propagated at `covariance_step` (5 s) | Through a 45 deg orbit (5.5 deg/s) a 5 s step averages 27 deg of heading into one update. The tier-2 test caught the planner overstating an orbit's calibration information by 19%; against a noise-free, real-rate filter on the same path the step alone accounted for 16% | A planner step also closes after `covariance_max_turn` (10 deg) of heading change: straight flight keeps 5 s steps, turns get about 2 s. The orbit's error against flown flights fell to 7% |

### Proposed after N4, ruled Dec 18 2026 before N5

Both answer one observation. In the N4 demo, between minutes 12 and 18, the
agent zigzagged along the zone edge (NW, W, S, E, N, W, W, W). The competing
plans differed by about 0.01 nats, so each replan was close to a coin toss,
and nothing carries intent from one decision to the next. The reflex level's
hysteresis (sec. 8) does not touch this: it governs takeover between levels,
not successive decisions within one.

| # | Now | Finding | Proposal |
|---|---|---|---|
| z | `cost_time_per_min` = 0.05 nats/min, assumed | Derived from the fuel budget, a minute is worth less, not more. A lost minute costs the value of the last sweep the budget would have afforded. With `coverage_fraction` 0.25 that is the 100th-best cell: 0.007 nats/min in the fixtures (whose best cell earns 0.39 nats/min), 0.009 to 0.018 in generated seeds 0 to 4. The constant already overcharges 3 to 7x. So under these preferences the dithering is economically almost free, and a fuel-derived cost will not stop it | **Two parts, each its own logged term.** (1) **Fuel shadow price**, recomputed at each decision: the value rate of the last sweep the remaining on-station time affords. It is small early and rises as fuel runs down or a headwind shrinks the budget, which is where scene 4 should bite. (2) **Timeliness, a stated preference outside fuel**: reconnaissance loses value with a half-life tau, so a minute costs (ln 2 / tau) x the value at stake. It is off unless Daniel sets tau; the fuel model cannot supply it. If neither part is wanted, keep the constant and say on the page that it is a preference, not a derived cost |
| aa | each replan starts from scratch | With near-ties, selection is noise | **A habit prior over policies** (the E term of active inference, the same device as the reflex level's habit on Continue): q(pi) proportional to E(pi) exp(-gamma G(pi)), with ln E = `commit_bonus` for plans that begin with the previous plan's next primitive, 0 otherwise. A new plan wins only if it beats continuing by commit_bonus / gamma nats in G (0.1 nats at commit_bonus 0.4, gamma 4: ten times the ties seen, about a tenth of one sweep's information). G and its identities are untouched; ln E is logged beside it. `commit_bonus = 0` is the ablation and reproduces N4 exactly. Tests: identical to N4 at 0; keeps the tail on a tie; still switches when a detection or fix moves a plan by more than the margin. Cost: reaction to new evidence can lag by at most that margin |

**Rulings (Dec 18 2026).**
- **z: accepted, both parts.** Fuel shadow price on. Timeliness on, with
  tau = `timeliness_half_life` = 2 h (assumed, 1 to 12 h). At launch that is
  about 0.047 nats/min in the fixtures and 0.03 to 0.07 in seeds 0 to 4,
  about the old constant, but it falls as the value at stake is collected.
  As built: the affordable count n is fractional (an integer count dropped
  both rates to 0 a whole sweep early); Return is not charged; V_togo charges
  its trip at the same per-decision rate; `time_cost = "constant"` reproduces
  N4 exactly (checked on a 20 min sampled flight: same decisions, same G).
- **aa: accepted as a trial** at `commit_bonus` 0.4 with gamma 4 (margin 0.1
  nats). Every agent in the N5 comparison gets the same habit prior, so the
  comparison does not measure it. `commit_bonus = 0` reproduces N4 exactly.

### Found while building z and aa (Dec 18 2026): ruled the same day

| # | Now | Finding | Proposal |
|---|---|---|---|
| ab | gamma = 4 ("as in the maze"); act on the action marginal | **aa as ruled does not stop the dithering.** In the demo scene with z and aa built, minutes 12 to 19 still zigzag (NE, E, E, S, N, W, W, N). Dissected: at gamma 4, q(pi) spreads over about 1,200 effective plans of 1,500 to 1,750 (gamma x sd(G) = 2.5 to 5), so the action marginal is nearly flat (median peak 0.12 over 13 primitives). The action is then chosen by the average quality of each first step's continuations, not by the best plan: the marginal's peak is the best plan's first step in only 7 of 14 decisions. Example, minute 12.9: Landmark's best plan was 0.007 nats off the lead and carried the habit bonus, but its continuations average 1.5 nats worse, so its marginal was 0.063 and Transit E won. Under the marginal, ln E = 0.4 multiplies one primitive's share by 1.5, which those averages swamp. Separately, the best plans are true near-ties: the best plan and the best plan with another first step differ by a median 0.006 nats (max 0.03). The same window, re-scored: the marginal's peak matches the best plan's first step in 7/14 at gamma 4 and 8, 10/14 at 16, 12/14 at 32, 14/14 at 64 (effective plans 1207, 1090, 805, 372, 104). This also matters for N5, which samples from the marginal: at gamma 4 a sampled agent is close to a random walk wherever no plan dominates | **Raise the precision and scale the habit with it.** gamma = 64 (outside the assumed range of 1 to 16, so a departure: the maze's precision was set for a much smaller tree), and commit_bonus = 0.1 x gamma = 6.4, which keeps the ruled 0.1-nat margin. Alternatives: (b) keep gamma 4 and act on the best plan rather than the marginal (departs from the spec's selection rule); (c) keep both and report the dithering as a property of this precision. **Ruled Dec 18 2026: accepted.** gamma = 64, commit_bonus = 6.4 |

**ab as flown (Dec 18 2026, demo scene `calibrate_edge_noflow`, seed 0, 40 min).**
Minutes 9 to 19 hold 2 decisions, against 14 before. Acting on the mode, the
marginal's peak is about 1.0 and the action is the best plan's first step in
20 of 21 decisions. gamma 64 without the habit flies almost the same path
with one flip (a Landmark at 23.8 min, then back), so precision does most of
the work and the habit removes the remaining flips on near-ties. Sampled, as
N5 will run, the agent continues its previous plan in 15 of 18 decisions.
In none of these flights did the agent orbit after a Landmark fix inside
the zone. The full N4 protocol, re-run at gamma 64, confirms it: 0/10 in
every case, against 7/10 and 9/10 at gamma 4, and the landmark detour now
appears, driven by the covariance (`hypotheses.md`, N4, second results
table).

### Ruled Dec 18 2026, before any N5 run

| # | Was | Problem | Ruling |
|---|---|---|---|
| ac | scene 1, calibrate at the edge | It has not happened in any form. At gamma 4 the agent calibrated by GPS turns while sweeping; the in-zone orbit that seemed to replace it came from the flat marginal (sec. 11 ab). At gamma 64 the agent never orbits | **Cut**, then **reinstated the same day as a new hypothesis** (H5.6) after it appeared unpredicted in threat_drift. Originally recorded as "does not occur under this spec: turns with GPS, including a Sweep's, calibrate first." H4.1 to H4.3 stay as strict xfails, as the record. No fixture is tuned to make it happen (rule 8) |
| ad | goal-only and certainty-equivalent value only confirmations (U_confirm) | One sweep from the prior almost never crosses 0.95, so on generated maps their 100th-best cell was worth 0 and their stake was about 0: nothing to aim for, and a comparison against them would show nothing | **U_detect for every agent:** pref_detect (3 nats, assumed 0 to 6) x the expected probability mass found, sum_j q_j (1 - prod_t (1 - Pd f_jt)) per touched cell, exact. It enters plans and V_togo's cell values. CE evaluates it with a perfectly known position (bucket -1), as it does U_confirm. On seed 0 the baselines' stake rises from about 0 to 3.7 nats (full 8.6). The full agent gets it too, so N4's gamma-64 table predates it. pref_detect = 0 is the spec's baselines |
| ae | H4.4 failed: no agent ever enters a threat | No fixture puts drift where it costs. In every N4 fixture the agent calibrates with GPS before entering | **Fixture `threat_drift`:** launch inside the jammed zone, flow available (it cannot see b), b = +3 deg, so the truth rotates east of the belief (1.6 km at y = 33 km). A 7 km threat clears the believed straight route north by 700 m on the east; by dead reckoning, the truth would be 960 m inside for about 65 s. A landmark 2.5 km west of the route. **Control `threat_drift_mirror`:** b = -3 deg, the truth drifts away (2.3 km clear). The geometry was set before any run, from the fixture's own b, and is stated as such |
| af | headwind_fuel's prior has two values | The fuel shadow price cannot move on a two-valued prior | **Fixture `headwind_fuel_graded`:** headwind_fuel with a prior that rises downwind (192 distinct values) |

The spec's lawnmower baseline is not built yet; it is needed for the N5
comparison on generated maps.

### Found while running H5.5 (Dec 18 2026): ruled the same day

| # | Now | Finding | Proposal |
|---|---|---|---|
| ag | z charges every plan for time except Return ("its flight ends the mission's value"); returning forfeits nothing | **Every planning agent turned home within minutes** on 13 of the first 14 generated maps of the H5.5 grid (full included; only seed 6 flew). At launch on seed 0: Return G = -2.185, the best other plan -2.137, which was itself "Transit N, Return". Every continuing plan paid 0.05 nats of timeliness and shadow cost; Return paid nothing, while abandoning a stake of 9.3 nats that the 3-primitive horizon cannot see. With timeliness off, no Return in 22 decisions. The fixtures never showed it: their 0.5 hot cells kept V_togo above the time cost. My error from z: I wrote "Return is not charged" without charging what it gives up | **C_forfeit:** a plan that ends in Return is charged the stake S it abandons. S is the value of the sweeps the fuel still affords, already computed for timeliness (sec. 6), and falls to 0 exactly when no sweep is affordable, which is when returning should be free. 0 under `time_cost = "constant"`, so N4 reproduction is unchanged. **Ruled Dec 18 2026: accepted, with a margin:** S is computed with one sweep's fuel held back (`return_margin_sweeps` = 1), so returning becomes free one sweep before the reserve line. Validated on 4 full missions (seeds 0 and 1): 5.3 to 5.4 h flown, no early return. **Open sub-question:** the agent now flies to the reserve line with no buffer. Two of four landed 0.1 and 0.2 kg below the 71 kg reserve. Options: (i) accept (0.3% of the reserve; C_fuel is the only margin); (ii) compute S with one sweep's fuel held back, so Return is free a sweep early |

### Found after H5.5 (Dec 18 2026)

| # | Now | Finding | Ruling or proposal |
|---|---|---|---|
| ah | V_togo charged the trip to the promised cell, not the promised sweep's own 220 s | A sweep inside the horizon paid its time cost; the same sweep promised past it did not, so deferring always scored about 0.2 nats better | **Ruled Dec 18 2026: accepted.** V_togo charges the trip plus `cell_sweep_time` (`togo_charges_sweep`). Alone it raised seed 3 from 1 to 8 sweeps in 2 h; it did not cure the wandering |
| ai | Timeliness (z) is a per-minute charge, (ln 2 / tau) x S | On generated maps that charge exceeds what the agent can earn. Seed 3: about 0.13 nats/min with the fuel price, so a 220 s sweep costs 0.49 nats while the best cell is worth 0.05 to 0.25. Every action loses; short transits lose least, and the forfeit stops it going home, so it hops 3 km at a time. The same overpricing makes a nearby re-sweep beat a trip to a fresh cell (seed 1: 18 sweeps of 10 cells). A per-minute cost applied to plans of different durations penalises long actions as such | **Ruled Dec 19 2026: accepted** (`timeliness_mode = "discount"`): keep tau = 2 h, but **discount each search gain by 2^(-t/tau)** at the time it is collected (mean end time of the plan's sweeps; V_togo's cell at the plan's end plus trip plus sweep), instead of charging time. The fuel shadow price stays a per-fuel cost: by construction it never exceeds the value of the last affordable sweep. Seeds 3 and 1, first 2 h: 18 sweeps of 18 cells (was 8 of 8) and 21 of 21 (was 18 of 10). `"rate"` keeps z as built |

### Found in H5.7 (Dec 19 2026): ruled the same day

| # | Now | Finding | Proposal |
|---|---|---|---|
| aj | U_detect = pref_detect x sum_j q_j (1 - prod_t (1 - Pd f_jt)): mass found, counting mass already found | Re-detection pays again. 57% of the full agent's sweeps in H5.7 were repeats, growing through each mission. The magnet is a target's neighbouring cell in 15/20 runs: the swath's edge catches the target, and every re-sweep earns about 2.6 nats for the same target | **Ruled Dec 19 2026: accepted** (`detect_new_only`, built as proposed; `SearchMap.U`). **U_detect counts only new detections.** The search map carries a second per-sub-cell belief u_j = P(target at j and not yet truly detected), updated per look like the presence belief but over three states (absent, present-undetected, present-detected), with the same independence approximation as N3. Then U_detect = pref_detect x sum_j u_j (1 - prod_t (1 - Pd f_jt)), exact as now. After a detection, u_j near the swath collapses and the reward for re-sweeping it goes with it. pref_detect = 3 nats unchanged. The CE agent uses its own u at bucket -1 |


### Found in the spec review (Dec 19 2026): ruled the same day

| # | Now | Finding | Proposal |
|---|---|---|---|
| ak | N5 compared agents on 20 generated maps, 5.5 h missions, wind as drawn; the spec's sweeps were not run | Missions cost about 6 core-minutes, so the spec's sweeps at 50 seeds per cell were out of reach. A profile of 90-minute missions (the spec's Compute assumption) on the plain generator: the agent searched near base, spent 0% and 4.6% of its time in a jammed zone and found nothing. A first crossing layout (zone between base and intel, threats on the zone's core) failed its manipulation check: the full agent flanked the zone under GPS (median time in zone 0%, 2.2%, 5.0% for small, medium, large; pilot seeds 1000 to 1003, `n5_sweep_pilot_behind.jsonl`) | **Ruled Dec 19 2026:** the sweeps fly 90-minute missions (`sweep.mission_minutes`) on `generate_crossing`, layout `inside`: one jammed zone two cells from the base, the intel inside it (bumps 1 to 2 cells wide, 3 km inside the edge, intel floor 0.05), threats on or beyond its edge. Pilot of the full agent (same seeds, `n5_sweep_pilot.jsonl`): median time in zone 31.5%, 45.3%, 66.7%. Settings in `config.Sweep`. The plain generator and H5.5 to H5.8 are unchanged. Both crossing pilots used seeds 1000 to 1003, outside the sweep's seeds 0 to 49, and recorded no outcome metric. The plain-generator profile used seeds 0 and 1 of `generate()`, a different scenario family from the sweep's |


### Found in sweep A's first run (Dec 20 2026): ruled the same day

| # | Now | Finding | Proposal |
|---|---|---|---|
| al | Goto primitives (Transit, Return, Landmark, Exit, the Sweep approach) steer by pure pursuit at goto_bank (30 deg, turn radius about 1.9 km) and end within arrive_radius (400 m) | Pure pursuit locks into an orbit when the target lies inside a turning circle: from rest, a target abeam within about 2.5 km is never reached in still air (old code: every start tested at 600 to 2,500 m abeam timed out at 1,800 s). Wind drifts the orbit until it passes through, so at nonzero wind the lock costs time rather than the mission. At 0 m/s it does not end: in sweep A's first run, all 11 planner failures at 0 m/s (and 9 of the lawnmower's 25) were fuel exhaustion while orbiting a target, and the planner itself predicted 1,800 s transits for such geometry. H5.1 to H5.8 and N4 were produced under this guidance; their records stand as run | **Ruled Dec 20 2026:** while the target lies inside either turning circle (radius from v_cruise and goto_bank), fly wings level; backstop: after a full signed turn without arriving, fly wings level to two turn radii, then pursue. Signed, because the believed heading jitters with each filter update and an absolute sum reached a full turn on straight legs. Python reference and C integrator changed line for line (agreement tests pass; new test `test_goto_escapes_an_orbit_lock_in_still_air`). Lawnmower, generate(0), 40 min: 6 sweeps (old guidance 5). The four failed 0 m/s missions rerun: all return. Play-mode replay tests skipped (recordings predate al; Play is parked). Not changed: the Orbit primitive still ends on an absolute turn sum, so jitter may end orbits slightly early. **Revised Dec 20 2026 after pilot seed 1001:** the turning-circle check is made once per goto (run out to two turn radii if the target starts inside, then commit to pursuit); rechecking while pursuing flipped with estimate noise near the boundary, and one flown sweep approach took about 280 s too long. In a noisy-estimate test (1 deg heading, 20 m position), 39 of 576 starts took over 300 s before the revision and none after (`test_goto_does_not_flip_between_run_out_and_pursuit`, which fails on the first version). Lawnmower, generate(0), 40 min: 7 sweeps (5 under the original guidance). Pilot 1001 at 0 and 25 m/s: planner sweeps 264 to 325 s at most, no failures, no long transit chains. Seen and not changed: the lawnmower's first sweep at 25 m/s took 632 s (edge cell, wind-blown lane turns; also before al) |


### Found on a pilot seed during sweep A's rerun (Dec 20 2026): ruled the same day

| # | Now | Finding | Proposal |
|---|---|---|---|
| am | A cell's one-sweep value (`_cell_values`), which sets V_togo, the shadow price (z) and the stake (ag), ignores threats; plans inside the horizon pay `cost_threat_per_min` for threat exposure | Pilot seed 1000 (crossing, 20 km, 20 m/s, 20%): from 48 to 71 min the full agent flew 22 min of straight transits and swept nothing (goal-only and CE would have chosen the same). At 48 min the stake was 5.5 nats and 10 of the 12 best cells lay inside a threat zone. Those cells inflated the shadow price (the marginal sweep, the 8th best cell at 0.57, was a threat cell), so no sweep the agent would make paid for its fuel, and inflated the forfeit, so Return cost more than flying; burning fuel shrank the stake until Return won. About half of sweep A's first-run planner missions landed within 1.5 kg of the reserve. A first fix that counted only cells worth a trip from the current position failed: the stake was 0 at launch and plain-generator seeds 2 and 9 went home within 6 to 8 min | **Ruled Dec 20 2026** (`cell_value_threat`): each mode's cell value is charged `cost_threat_per_min x cell_sweep_time x` the share of the cell inside a threat zone (7 x 7 points per cell), so V_togo, the shadow price and the stake see what plans inside the horizon see. Seed 1000: no transit chain longer than 4 for full, 11 sweeps (8 before), 71% of the time in the zone. Plain-generator seeds 0 to 13 (the ag check): all still flying at 15 min. Exposure uses cell geometry, not the believed position, so it does not depend on the covariance (an approximation for full and goal-only). Test `test_threat_covered_cells_are_charged_their_exposure` |

**Defaults taken with these rulings (Dec 18 2026).**
- The planner treats flow dropout as a thinned measurement schedule (rate times 1 - dropout). That is first-order expected information, not exact. The dropout rate is part of the known map (`Scenario.known()`), like terrain.
- Fixture tests take the mode of the action marginal and report its probability. Demos and N5 sample from the marginal.
- No slow-cruise Transit unless the headwind scene shows it is needed (N1 note 1).
- The aircraft's airspeed hold closes on its own air-data sensor, so true airspeed is V_cmd / (1 + k). The agent commands, and knows, only the measured airspeed.
- Fuel burned is read from a fuel gauge, which the agent knows exactly.

### Ruled Dec 20 2026, before any N7 code

| # | Spec or model says | Problem | Ruling |
|---|---|---|---|
| an | sec. 3.4: "the same parabolic polar as the 3-DOF model"; Beard-McLain drag | Beard-McLain's polar on the angle-of-attack lift plus C_D,delta_e delta_e differs from the 3-DOF polar on total C_L by 3.9% at cruise trim (closure mass) and 5.4% (MTOW): the whole 5% fuel tolerance, and negative drag for up-elevator | 6-DOF drag = C_D_p + k_i C_L,total^2; C_D,delta_e is kept in config, unused |
| ao | Beard-McLain stall blend at alpha0 = 27 deg | Lift keeps rising past config's C_L_max (1.4 at 12 deg): the 6-DOF model would not stall where the 3-DOF stall speed and margin say | alpha0 derived so the blended C_L peaks at C_L_max (15.9 deg; peak at 13.1 deg) |
| ap | sec. 3.4: T = min(P_avail, throttle P_avail) eta_prop / V_a | `power_available` already includes eta_prop: thrust 20% low | T = throttle P_thrust / V_a; fuel = throttle P_thrust / eta_prop * bsfc (doc correction) |
| aq | test 5 (funnels) in N7; the repertoire in `maneuvers.py`, an N9 file | The test cannot run without the maneuvers | Build the six maneuvers as closed-loop autopilot modes and the funnel machinery in N7; N9 picks among them. Break turns: full power, altitude hold, bank capped by the stall margin at current speed and mass (at MTOW a 60 deg level turn needs about 118% of power) |
| ar | the autopilot has attitude and airspeed hold | A steady level turn needs an altitude loop; a coordinated turn needs sideslip control | Add altitude hold and a sideslip hold on the rudder; airspeed by throttle. (As built the altitude loop drives a load-factor loop, not pitch: av) |
| as | integrator unspecified | | RK4 at sim.dt_6dof = 0.01 s; the energy test decides |
| at | Dryden at the 3-DOF level is horizontal only | The 6-DOF model needs gusts that make moments | u, v, w body gusts through the air-relative velocity; angular gusts left out with a number (sec. 4.1). Funnels built under moderate turbulence, coverage also checked under light and calm (Daniel: "all 3") |
| au | compute | | No 6-DOF full-mission sweeps; funnels precomputed offline (`experiments/n7_funnels.py`) |

Process: N7 lives on branch `n7-6dof` and merges only after sweep A run 3's
results are committed, so the code that produced them stays the committed
code.

### Found while building N7 (Dec 20 2026): ruled the same day

| # | Ruled or first built | Finding | As built |
|---|---|---|---|
| av | ar: altitude hold through a pitch-attitude loop | A pitch-attitude altitude hold went unstable in a 30 deg bank (growing 8 s oscillation): in a bank, elevator also tightens the turn, and pitch attitude stops measuring the flight path. Separately, the first airspeed loop (0.5 rad/s, about 1.1 throttle per m/s) outran the 0.5/s throttle rate limit and limit-cycled; once stable, it chased gusts. The bank integral wound up through the roll-in (4 deg overshoot) | **Load-factor inner loop** for the elevator (alpha from the lift model, moment-balance trim, short-period PD, integral on n error); altitude and pitch hold command n_c; the stall margin caps n_c. Airspeed loop at 0.15 rad/s on airspeed low-passed with a 5 s time constant. Bank integral only within 5 deg of the target. The same loop is the reflex level's direct load-factor path |
| aw | test 5: "each funnel contains at least 95% of fresh Monte Carlo trajectories" | A funnel calibrated on the runs that fit it covered 0.94 to 0.98 of fresh runs at a 0.99 target (estimated covariance overfits) | **Split-conformal funnels:** half the build runs fit mean and covariance, half set the radius. Fresh coverage 0.983 to 0.995 under moderate, 1.000 under light and calm (`results/n7_funnels.json`) |
| ax | sideslip hold (ar) | Holding beta = 0 leaves a side force from the aileron and rudder deflections a steady turn needs; the turn rate comes out 0.9% below g tan phi / V (0.1% with those control side forces zeroed) | Kept: well inside the 2% test, and a real difference between the models. Holding zero lateral acceleration instead would close it |

**Rulings (Dec 20 2026).** av: accepted ("seems unavoidable"). aw: accepted. ax: accepted, kept as built.

---

### Found while building N6 (Dec 20 2026): built as proposed, accepted Dec 21

| # | Spec or handoff says | Finding | As built |
|---|---|---|---|
| ay | the viewer lives in `viewer/` | the kept code is in `web/` | Kept `web/` |
| az | the baselines' picks "from the same evaluations"; the handoff expected CE to need a second evaluation | It does not. The planner has always scored all three agents at every decision from one tree (sec. 6), CE with zero covariance, and logged each pick | The replay stores each agent's pick, probability, best plan and terms, under the flying agent's habit prior. No extra evaluation |
| ba | (handoff) about 3 MB uncompressed per scene | Scene 4 is two 5.2 h missions: 7.2 MB as text, 1.7 MB as a web host sends it. The other three are 0.3 to 1.8 MB as text | The budget is 3 MB **gzipped** per scene, and a test fails above it. Each scene loads only when opened |
| bb | mission stream "per decision"; the viewer computes nothing | A believed track needs the belief between decisions, and sigma, ellipse axes and the wind wedge are computed quantities | Added `mission.belief` at the mission log's own 1 Hz, with those quantities as columns, and a `score` stream (true position error) kept apart from anything the agent knows |
| bc | recording needs hooks in mission and estimation code | Both already log everything. Only the true wind was out of reach | One read-only callback in `fly_mission`, given truth and wind, never the agent |
| bd | scene 1 is an orbit at the edge; scene 4 is CE running short | Neither happens (H4.1, H4.2, H5.4, H5.9a) | Scene 1 shows H5.6's step-out; scene 4 shows the null and says so |

**Rulings (Dec 21 2026).** ay to bd: all accepted, including the two
that differ from the handoff (az: no second evaluation for CE's pick; ba:
the budget is 3 MB gzipped per scene). Release 1 is published on
`danielketterer.github.io` under `recon/`, linked from the
graduate-research entry.

---

### Ruled Dec 21 2026, before any N8 code

| # | Spec or model says | Problem | Ruling |
|---|---|---|---|
| be | flat costs: threat 2 nats/min, loss of separation 30 nats, fuel shortfall 50 nats | Three unrelated numbers. Nothing says what a hazard costs in terms of what it can destroy | **One principle:** a hazard costs P(loss) x (A + S). A = 50 nats is the aircraft, S is the planner's stake (sec. 6, the value of the sweeps it can still afford). Threat zones: 4% chance of loss per minute (2.0 nats/min at S = 0, as before). Loss of separation: weight 0.6 (30 nats at S = 0, as before). The flat prices stay behind a switch that reproduces N5 |
| bf | a traffic sensor of range and bearing: 50 m, 1 deg, 10 km, +/-110 deg, 1 Hz | none | The spec's non-cooperative sensor, as already in `config.Sensors`. (The ruling was put to Daniel as also measuring range rate; the spec does not, so it is not added) |
| bg | altitude fixed at the mission and tactical levels; the tactical repertoire climbs and descends | The spec contradicts itself, and the 3-DOF model has no height | The tactical level plans and flies the 3-DOF model with height and climb angle added, including the trade of speed for height (sec. 3.5). A test holds it to the 6-DOF model, as N7 did for turns. The mission level stays at fixed altitude |
| bh | climb or descend 150 m; vertical separation 150 m | One climb ends on the separation line: 155 m at 20 s, past 150 m only after about 15 s | Step 200 m: past 150 m in 8.4 to 9.0 s, inside one segment |
| bi | 0 to 3 intruders | If density is the same everywhere, the encounter-rate belief has nothing to learn | Traffic density differs by region; the values go in the pre-registration |
| bj | the tactical level decides every 1 to 2 s | 343 plans per decision over a 90-minute mission is far past N5's compute | It wakes only when an intruder is inside a range gate |
| bk | separation losses over "the encounter set" | N5's lesson: a belief is worth little when its uncertainty is small next to the hazard | The encounter set is built where intent uncertainty is large next to the separation; the reason is stated in the pre-registration |

### Ruled Dec 22 2026, on starting N8

| # | Spec or model says | Problem | Ruling |
|---|---|---|---|
| bl | a traffic sensor of range and bearing | It measures no height, yet the tracker needs it: one of four intent modes is climb or descend, and separation has a vertical part | Add an elevation angle with the bearing's 1 deg noise. Not built yet |
| bm | be: threats cost P(loss) x (A + S); am: cells inside a threat zone are charged the threat price | S is made of cell values that the price made from S lowers | Compute S once from cells charged at S = 0, then use it for every threat price (sec. 9, with the measured error). A root-finding version was built and dropped: it changed S by at most 0.9% |
| bn | at least 50 seeds per primary cell | At 50, halving a 20% loss rate is detected in 32% of studies | 200 seeds for the encounter comparison (90%), 100 for the upward-link ablation (0.21 targets at 80% power). Reopened only if pilot timing puts the scored runs above 14 h on the laptop (8 h at first; raised by Daniel Dec 22 2026) (`hypotheses.md`, "N8. Statistics") |
| bo | cutting the upward link must worsen "at least one mission metric" | Choosing among five independent metrics afterwards passes a useless link about 12% of the time | One primary metric, named now: targets detected. The rest are descriptive |
| bp | nothing on whether the encounter set is hard enough | A set the baselines already survive tests nothing | Each baseline must lose separation in at least 10% of pilot seeds. The pilot never looks at the full agent |
| bq | be: S is "the planner's stake" | Each agent has its own S, or all share one | Each agent's own, as time is already priced. The tactical agents fly under one mission planner and so share its S; between mission agents, full pays slightly more per minute of threat than goal-only |
| br | tactical agents: full, rule-based, most-likely-intent | Full differs from most-likely-intent in two things, risk over all modes and the information gain, so a win cannot be credited to either | A fourth agent, no-information: full without the intent information gain, N5's goal-only one level down. Secondary; the spec tests are unchanged |
| bs | nothing on how often keeping sight and turning away conflict | The information term can only matter where they do, so the encounter mix alone could decide whether it pays | Half the encounters force that choice, by generated geometry, fixed before any run; the two halves are also reported separately |
| bt | cutting the upward link must worsen a mission metric | A link that never changes a decision gives a difference of 0 by construction, which would read as a link that does not help | On pilot seeds the two arms must fly different tracks in at least half the missions, or the test is reported as open. The pilot sees only whether tracks part |
| bu | the full agent holds the intruder in view "until intent resolves" | No number for "resolves", nor for how often | Resolved: one mode's probability first reaches 0.9. Full keeps sight until then in at least 8 of 10 seeds; rule-based loses it before then in at least 8 of 10 |
| bv | IMM mode probabilities match a brute-force enumeration; ruling i: "uses a tolerance" | The tolerance was never given a number | Mean error at most 0.05, largest at most 0.15 (test setup in `hypotheses.md`, "N8. Tracker test"). A failure is reported, not loosened |
| bw | bv's test covers 8 returns | 8 s hardly separates the intents, so the test is weak | **Vetoed Dec 22 2026:** the 30 s test does not join the spec test. It was proposed after its result was seen, and "worst of 1,550" is harsh. The result (mean 0.012, largest 0.21) stays as a diagnostic. Instead, N8's planner is to be run on the tracker's belief and on the near-exact one, counting how often the chosen plan differs |
| bx | bk and bs: intent uncertainty large, half forced | Neither said how it is built | **Accepted Dec 22 2026.** The encounter set of sec. 5.3. The first version (loss share 0.25 to 0.75) was made harder: doing nothing lost only 28 to 32%, too little room below it. Changed before any agent existed |
| by | bi: density differs by region | No values | **Accepted Dec 22 2026, as a guess** ("a stab in the dark ... reasonable on intuition"); the pilot checks it. 3 x 3 regions, 3 busy at 12 encounters per hour flown, the rest at 1 |
| bz | bx keeps only encounters that hang on intent | A win there says nothing about ordinary traffic, or about needless dodging | **Accepted Dec 22 2026.** A diagnostic set, seeds 0 to 99, without that rule: descriptive, no verdict, cannot change one |
| ca | nine kinds of segment, not defined further | Repeated climbs would stack; "continue" is undefined off the path | **Accepted Dec 22 2026.** Sec. 7, *Plans* |
| cb | deviation with an allowance; extra fuel | No units, and a 30 s horizon rewards borrowing height or speed | **Accepted Dec 22 2026.** Sec. 7, *Costs*. The allowance is fixed for now; its link to fuel margin (sec. 9) comes with the upward link |
| cc | I(mode; returns), 64 samples per mode | Up to 30 returns per plan is too many to score exactly | **Accepted Dec 22 2026.** Sec. 7, *Information* |
| cd | nothing on near ties, or on the rule's range | The planner chattered between equal plans | **Accepted Dec 22 2026, as guesses.** Sec. 7, *Choice* |
| cf | a "keep it in view" fixture | No scene given | **Accepted Dec 22 2026, with its limit stated.** `experiments/n8_scene.py`. Passes bu, but does not show the information term at work (`hypotheses.md`, H8.7) |
| cg | the messages of sec. 9 | What counts as an encounter, what it cost, and when the tactical level takes over are not defined | **Accepted Dec 22 2026.** Sec. 9, *As built* |
| ch | bt: the two arms must fly different tracks in half the pilot missions | Actions are sampled, so any change in G can part the tracks: they parted in a pilot mission whose linked arm met no traffic | **Accepted Dec 22 2026, tightened.** Replaces bt: in at least half the pilot missions, at some decision after at least one intruder has been met, the mission level's most probable action differs from what it would be, on the same belief, with the prior's charge. And missions must meet enough traffic (`hypotheses.md`, H8.6) |
| ci | cg: c_avoid is the mean bill of the encounters met | One loss of separation bills 35 nats. In pilot mission 1010 it came first, the mean rose to 12.6 nats everywhere, and the aircraft went home after 11 minutes | **Accepted Dec 22 2026.** Learn the chance of a loss apart from the cost of dodging (sec. 9) |
| cj | by: 3 busy regions at 12 per hour, the pilot to check | 7 of 20 pilot missions met no intruder; median 2.5 | **Accepted Dec 22 2026.** 4 busy regions at 24 per hour. Pilot: a median of 10 met, 2 of 20 missions met none, gate ch passes at 85% |
| ck | bx: one intruder per encounter; the spec allows 0 to 3 | Most-likely-intent loses only 6% on bx, under gate bp's 10% | **Ruled Dec 22 2026 (Daniel chose it over scoring without this comparison).** Two or three intruders at once (sec. 5.3). One try: if a baseline still loses under 10%, the scored set goes back to bx, H8.1 is scored, and H8.2 to H8.5 and the bet are reported as not testable here. **Passes: rule-based 32%, most-likely-intent 14%** |
| cl | H8.5: information pays in the forced half and not in the free half | In ck's set 98 of 100 free seeds contain a forced companion | **Accepted Dec 22 2026.** H8.5 withdrawn before any scored run; the split by the first intruder's label is printed as a description. H8.4 still asks whether information pays |
| cm | bo: one metric for the upward link, targets detected | A loss does not end a mission, so a link that prevents losses by avoiding busy regions could find fewer targets and score as a failure | **Ruled Dec 22 2026, before any scored run.** Two named metrics, targets detected and losses of separation per mission, each with a 97.5% interval. Either can pass the spec test; one up and one down is reported as a trade (`hypotheses.md`, H8.6) |
| cn | C_fuel is 50 nats x P(landing short of the reserve), the same however short | Once every plan is short, every plan pays 50, so Return has no advantage and any search gain beats it. All five traced fuel failures of N8 ended this way, with fuel to land (`hypotheses.md`, "A planner defect") | **Approved Dec 23 2026.** The 50 stays. Added: 50 x E[share of the reserve used on landing], from 0 at the line to 50 with the tank dry (`mission.cost_reserve_used`; 0 reproduces N4 to N8). Checks pass: the five traced missions land, 20 calm ones are unchanged |
| co | al: before turning back to a near target, fly level until 2 turn radii away | Into a strong wind the turn drifts past and the run-out repeats; two missions circled the base for 9 minutes until dry | **Approved Dec 23 2026.** 2.5 turn radii, for Return only (`mission.return_runout`; 2 reproduces N4 to N8). Checks pass: with cn and co, 32 of 32 re-flown missions return |
| cp | The reflex guards the tactical volume, 2 km x 150 m; T_h 5 s | The spec's 1.5 km trigger lies inside 2 km, and a climb needs 7 to 8 s to clear even 137 m. As written, no trigger could ever be in time | **Accepted Dec 23 2026.** The reflex guards the public well-clear volume for non-cooperative traffic, 2,200 x 450 ft (670 x 137 m), with T_h = 10 s, the spec's upper end. Near mid-air collisions (500 x 100 ft) are counted beside it |
| cq | Surface layer 30 m with z* = 200 m; F alert 0.105 "to confirm" | The paper fixes z*/eps = 12.5, so 30 m was not its model. The alert level is defined on a 1 km average | **Accepted Dec 23 2026.** eps = z*/12.5 = 16 m. Alert at F averaged over 1 km >= 0.105, now with a public source |
| cr | e: cells sit on the approach; no loss defined | At low altitude the aircraft has power to spare: cells take its stall margin, not its height | **Accepted Dec 23 2026.** 3 degree path, 1.3 stall speed, closure mass. A shear loss is airspeed below 1.2 stall speed (`limits.stall_margin`). Detected trigger at 3 m/s under approach speed: the usual 15 kt would fire after the loss, a baseline built to fail |
| cs | Sec. 5.4: intents held fixed over T_h; chances summed over intruders; a two-state shear belief | A turn that starts within the ten seconds would count as impossible. Sums can pass 1. Where and how strong a cell is decides the hazard | **Accepted Dec 23 2026.** Switching inside T_h by the tracker's own chain; 1 - product over intruders; "a cell ahead" spread over place, strength and width |
| ct | The full tactical level flies under the reflex | Proposed: leave out its information term, to save time | **Withdrawn Dec 23 2026,** when Daniel asked for proof. N8's evidence is from traffic seen far out, so the pilot was flown both ways: 252 of 288 pairs are the identical flight, and 1 of 192 hazard outcomes differs (`n9_pilot.jsonl`, `n9_pilot_noinfo.jsonl`). Close to harmless, but not certain, and it saves only 29% of the time (12.6 s a flight against 17.6), not the two thirds claimed from N8. N9 flies the full agent |
| cu | Onset time: when the intruder starts the turn or climb that makes the conflict | Seen from afar such traffic never gets through: the tactical level alone let in 0 of 32 | **Accepted Dec 23 2026.** Onset is when the traffic is first picked up, the spec's "detectability". Events converge on purpose: inner half of the volume, closing at 150 m/s or more |
| cv | aq: funnels from level flight, on a mass and speed grid | Taking over in a turn or climb, the look-up was wrong by up to 119 m at 5 s and spoiled dodges that were working | **Accepted Dec 23 2026.** Starting bank and climb rate join the grid |
| cw | Hysteresis: engage at theta, release at a share of it | Not enough: the switch still flipped, up to 25 times a second, or handed back too soon | **Accepted Dec 23 2026.** One P for both sides; no release while detected or while the traffic is still coming; a detection alone does not re-engage within T_h; at the end of a funnel, the next maneuver is looked up. Climbs end before the stall margin |
| cx | The reflex acts whenever its precision is highest | On a hazard no maneuver improves, a maneuver only adds risk | **Accepted Dec 23 2026.** It also needs a maneuver that beats going on by the habit prior. Same rule for detection-only |
| cy | Theta per region from the encounter rate (a busy region is contested) | With a track in view, traffic density says nothing about whether this one is a hazard | **Proposed Dec 23 2026.** The region holds the share of its traffic that was a hazard, by the reflex's own judgement, and shifts the threshold by Bayes (sec. 9) |
| cz | "Cut the downward link": no scenario given | A threshold that adapts needs meetings to learn from | **Proposed Dec 23 2026.** Tours of 24 meetings in two regions, hazards 70% and 5% of the traffic (guesses), the same meetings with the link and without |
| da | "The ROC curve of the full hierarchy dominates" | Two noisy curves cross somewhere by chance; no rule says when one dominates | **Proposed Dec 23 2026.** The mean height between the curves over the false-activation rates both reach, interval above 0. The share of that range where full is on top is reported beside it |
| db | cx: detection-only obeys the belief's veto as well | With a long detection range it is always detecting and the belief alone decides, so its ROC curve is full's | **Proposed Dec 23 2026.** H9.1 to H9.3 keep it, as the stronger baseline. H9.4 is scored against a purely reactive detector, which dodges whatever it detects; the other curve is reported beside it |

Notes on be. S ran from 7.8 and 6.2 nats at takeoff to 0 before the return
on two crossing missions (seeds 1001, 1002), so the price moves by about 15%
over a mission; the level matters more than the scaling. Pricing on S alone
was rejected: it falls to 0 and the agent would turn reckless. The 0.6 is a
stated preference about near misses, not a collision probability. The linear
rate slightly overstates long exposures: the exact loss 1 - exp(-0.04 T) is
9% lower at 5 minutes.

Measurements behind be, bg and bh: `tools/n8_measurements.py`.

---

## 12. Test map

| Claim | Where | Status |
|---|---|---|
| Every parameter is public, setting or assumed; assumed values lie in their range | `test_config.py` | R1, passing |
| Unit conversions and ISA | `test_config.py` | R1, passing |
| Drag closure is physical; Aerosonde drag cannot reach V_max | `test_config.py` | R1, passing |
| Cruise and orbit turns clear stall; a 60 deg turn at MTOW does not | `test_config.py` | R1, passing |
| Observability table in sec. 4.3; flow's invariance under joint rotation | `test_r1_observability.py` | R1, passing |
| N1 to N3 acceptance, as amended by sec. 11 | `test_n1_*`, `test_n2_nav.py`, `test_n3_search.py` | passing |
| N4: G = sum of terms; G = -(epistemic + pragmatic); q and the action marginal; baselines drop the right terms | `test_n4_planner.py` | passing |
| N4: plan terms equal an independent recomputation from the plan's nodes | `test_n4_planner.py` | passing |
| N4 tier 1: batched rollout equals `nav_ekf` to 1e-8 (net and per-step IG) | `test_n4_planner.py` | passing |
| N4: resolution IG equals the coarse-grained mutual information (11 w) | `test_n4_planner.py` | passing |
| N4: IG_nav = 0 with (w, b, k) known (with R0); plain IG vanishes linearly; positive when b, k unknown (11 r) | `test_n4_planner.py` | passing |
| N4: threat probability against 400k-sample Monte Carlo (11 x) | `test_n4_planner.py` | passing |
| N4: search terms against exact enumeration, a large reference, subadditivity, `SearchMap.expected_information`, pymdp (11 s, u) | `test_n4_planner.py` | passing |
| N4: C path integrator equals the Python reference to 1e-9 | `test_n4_planner.py` | passing |
| N4: the agent never reads truth (static and run time) | `test_n4_planner.py` | passing |
| N4 tier 2: orbit with GPS within 20% of the flown filter | `test_n4_tier2.py` (slow) | passing (+7%) |
| N4 tier 2: Landmark then Orbit in a zone within 20% | `test_n4_tier2.py` (slow) | **fails, reported** (+27 to +38%), strict xfail |
| N4 scenes H4.1 to H4.6 | `test_n4_scenes.py` (scene), `experiments/n4_scenes.py` | see `milestone_notes.md` |
| N5 sweeps: crossing family geometry, budget, cells, bootstrap (ruling ak) | `test_n5_sweep.py` | passing |
| Goto guidance reaches a target inside its turning circle in still air, C equal to Python (ruling al) | `test_n4_planner.py` | passing |
| N8: scaled prices equal the flat ones at S = 0; each agent pays its own stake's price; one stake prices plans, V_togo and the shadow price; one-pass stake within 2% of the self-consistent one (rulings be, bm) | `test_n8_costs.py`, `tools/n8_mutants.py` | passing |
| N8 spec test 1: IMM against enumeration, 8 returns (ruling bv). Also mixing moments, conversion, association, clear intents | `test_n8_imm.py`, `tools/n8_mutants.py` | passing (mean 0.0001, worst 0.004), but weak |
| Diagnostic, not a test (bw vetoed): the IMM over 30 s | `PYTHONPATH=. python tests/test_n8_imm.py` | mean 0.012, worst 0.21 |
| N8 traffic: dwell and flight of an intent; the outcome hangs on intent; forced labels against a flown turn and the sensor; rates by region; paired arms; tracks started, kept and dropped | `test_n8_traffic.py`, `tools/n8_mutants.py` | passing |
| N8 spec test 2: information gain exactly 0 out of view or range. Also its bound and accuracy; risk by counting; no free lunch in fuel; agents differ only where they should; agents act on returns only | `test_n8_tactical.py`, `tools/n8_mutants.py` | passing |
| N8 spec test 3: "keep it in view" (bu) | `experiments/n8_scene.py` | passing: full 10/10, rule-based 0/10. No-information and most-likely-intent also 10/10 |
| N8 upward link: report against flight, charge against bill, the cut arm learns nothing, no traffic no change (rules set before the code) | `test_n8_link.py`, `tools/n8_mutants.py` | passing |
| N9 downbursts: mass conserved, peak where and as large as the paper says, still at the ground, sign and size of F | `test_n9_hazards.py`, `tools/n9_mutants.py` | passing |
| N9 conflict belief: against a slow separate count; forecasts come true as often as they say; same futures for every maneuver; own path against the 6-DOF flight | `test_n9_hazards.py`, `tools/n9_mutants.py` | passing |
| N9 spec test 6 (F = surprise): intent belief and shear belief. Shear also against the joint density of the whole history; calibration; fires before the airspeed limit | `test_n9_hazards.py`, `tools/n9_mutants.py` | passing |
| N9 controller: threshold and hysteresis, no chatter by either trigger, agents differ only in triggers, the way that clears is chosen, nothing done when nothing helps | `test_n9_controller.py`, `tools/n9_mutants.py` | passing |
| N9 look-up: fresh flights from banked climbs and descents, both sides; shear table against flights; residuals measure the wind | `test_n9_controller.py`, `tools/n9_mutants.py` | passing |
| N9 spec test 2, "inferred dodge": traffic and wind shear | `test_n9_controller.py` (slow) | passing: full escapes; detection-only fires too late (traffic) or without effect (shear) |
| N9 links and scoring: threshold is Bayes, bounded, silent when cut; reports carry no truth; reuse only where a flight cannot differ; curves, clusters and verdicts on made-up results with known answers | `test_n9_links.py`, `tools/n9_mutants.py` | passing |
| N9 spec tests 1, 3, 4 and 5 | `experiments/n9_compare.py`, once the hypotheses are accepted | to come |
| N6: recording changes nothing; round trip; stream rates; sparse map equals the agent's; terms make G; reader refuses unknown versions | `test_n6_replay.py` | passing |
| N6: recorded scenes are the registered flights; every button's frame meets its predicate and nearby frames do not; size | `test_n6_scenes.py` | passing |
| N6 spec tests: every number traces to a field at the frame on show; buttons land; phone width | `test_n6_page.py` (needs Playwright), `web/check_replay.py` | passing |
| N7: trim at cruise with surfaces in limits; level-trim fuel equals 3-DOF | `test_n7_dynamics.py` | passing |
| N7: steady turns match 3-DOF radius and rate (2%), fuel (5%); settled; same track on the same 3-DOF command (frame and bank-sign boundary) | `test_n7_dynamics.py` | passing (radius +0.9 to +1.1%, rate -0.9 to -1.1%, fuel -0.1 to -0.3%) |
| N7: saturation detected and logged (rate, position, break-turn aileron) | `test_n7_dynamics.py` | passing |
| N7: zero-drag glide energy (1e-8), fourth-order error, torque-free rotation, moment response against J^-1 M | `test_n7_dynamics.py` | passing |
| N7: 60 deg level turn not holdable at MTOW (margin binds, height lost), holdable at closure mass | `test_n7_dynamics.py` | passing |
| N7 test 5: funnels contain >= 95% of fresh runs (six maneuvers, two masses; moderate, light, calm); calm funnel and closure funnel fail as they should | `test_n7_funnels.py` (mostly slow) | passing (worst 0.983) |
