"""Configuration for active-inference-recon.

Every parameter declares where its value comes from, in field metadata:

    public   a published source, named in SOURCES
    setting  a scenario or design choice stated in the spec (a choice, not a
             claim about any real aircraft or environment)
    assumed  a value chosen here, with the range it may be swept over

Quantities computed from other parameters live in `derived()`, never as
free parameters, so each one traces to its inputs.

Frames and units (shared with the replay viewer):
    SI throughout; angles in radians unless the name ends in _deg.
    World frame: x east, y north, psi (heading) counter-clockwise from east,
    wrapped to (-pi, pi]. Search cell (c, r): column c from the west edge,
    row r from the south edge, center ((c + 0.5) * cell, (r + 0.5) * cell).
    Body frame: x forward, y left, z up (the right-handed planar convention
    of the maze). The 6-DOF model (N7) uses aerospace NED/FRD internally and
    converts at its boundary.
"""

from dataclasses import dataclass, field, fields, asdict, is_dataclass
import math

KT = 0.514444          # m/s per knot
MPH = 0.44704          # m/s per mile per hour
LB = 0.45359237        # kg per pound
FT = 0.3048            # m per foot
SHP = 745.69987        # W per shaft horsepower
DEG = math.pi / 180.0
G0 = 9.80665           # standard gravity (m/s^2)

SOURCES = {
    "usaf": "U.S. Air Force, MQ-9 Reaper fact sheet, af.mil Article 104470 "
            "(current as of Jan 2025); same block on unit copies (162nd Wing)",
    "usaf-holloman": "U.S. Air Force, MQ-9 Reaper fact sheet, Holloman AFB "
                     "copy (Article 3730530): 'Max Speed: 240 KTAS'",
    "nmusaf": "National Museum of the USAF, YMQ-9 Reaper fact sheet: "
              "'cruising speed of about 230 mph'",
    "bm": "Beard and McLain, Small Unmanned Aircraft: Theory and Practice "
          "(Princeton, 2012), Aerosonde parameters as published in "
          "byu-magicc/mavsim_public, mavsim_python/parameters/"
          "aerosonde_parameters.py. Values only; no code is copied (GPL-3).",
    "mil8785c": "MIL-F-8785C (1980), sec. 3.7.2.1 (Dryden form and scale "
                "lengths) and Figure 7 (intensity vs altitude by probability "
                "of exceedance), as transcribed in JSBSim FGWinds.cpp",
    "ob88": "Oseguera and Bowles, A simple, analytic 3-dimensional downburst "
            "model based on boundary layer stagnation flow, NASA TM-100632, "
            "1988 (public, US Gov work)",
    "bowles-f": "Bowles F-factor, F = (dW_x/dt)/g - w_h/V; 1 km average and the "
                "0.105 hazard level as in NASA and FAA wind-shear work (Proctor, "
                "Hinton and Bowles, A windshear hazard index, 2000, and the NASA "
                "wind-shear data sets)",
    "do365": "RTCA DO-365B well-clear volume for non-cooperative traffic, 2,200 ft by "
             "450 ft, and the near mid-air collision volume, 500 ft by 100 ft, as given "
             "in public FAA and NASA papers",
    "isa": "International Standard Atmosphere, troposphere (ICAO Doc 7488)",
    "spec": "Spec: Active inference for GPS-denied reconnaissance, "
            "D. Ketterer, Dec 18 2026",
}


def _p(value, unit="", *, src=None, setting=None, assumed=None, note="", used=True):
    kinds = [k for k, v in (("public", src), ("setting", setting), ("assumed", assumed))
             if v is not None]
    if len(kinds) != 1:
        raise ValueError("a parameter needs exactly one of src, setting, assumed")
    meta = {"unit": unit, "kind": kinds[0], "note": note, "used": used}
    if src is not None:
        meta["source"] = src
    if setting is not None:
        meta["setting"] = setting
    if assumed is not None:
        meta["range"] = tuple(assumed)
    if isinstance(value, list):
        return field(default_factory=lambda v=value: list(v), metadata=meta)
    return field(default=value, metadata=meta)


# ------------------------------------------------------------------ airframe
@dataclass
class Airframe:
    """Public MQ-9 values. Everything else about the aircraft is generic."""
    span: float = _p(20.1, "m", src="usaf")
    length: float = _p(11.0, "m", src="usaf")
    mass_empty: float = _p(2223.0, "kg", src="usaf")
    mass_mtow: float = _p(4760.0, "kg", src="usaf")
    fuel_capacity: float = _p(4000 * LB, "kg", src="usaf", note="4,000 lb")
    power_max: float = _p(900 * SHP, "W", src="usaf", note="900 shp, sea level")
    v_max_tas: float = _p(240 * KT, "m/s", src="usaf-holloman",
                          note="240 KTAS; the spec cites the Marine Corps "
                               "MQ-9A page, not re-checked in R1")
    v_cruise: float = _p(230 * MPH, "m/s", src="nmusaf",
                         note="230 mph = about 200 kt. The current af.mil "
                              "sheet no longer lists cruise speed")
    ceiling: float = _p(50000 * FT, "m", setting="spec, Aircraft model table",
                        note="not on the current af.mil sheet; changes no "
                             "decision (fixed altitude)", used=False)


# ------------------------------------------------------------- aerodynamics
@dataclass
class Aero:
    """Beard-McLain Aerosonde nondimensional coefficients, applied to the
    Reaper-class span and mass. Geometry keeps the Aerosonde aspect ratio
    (b^2/S = 2.8956^2/0.55). Drag is the exception: see C_D_p below."""
    aerosonde_span: float = _p(2.8956, "m", src="bm")
    aerosonde_area: float = _p(0.55, "m^2", src="bm")
    aerosonde_mass: float = _p(11.0, "kg", src="bm")
    aerosonde_Jx: float = _p(0.8244, "kg m^2", src="bm")
    aerosonde_Jy: float = _p(1.135, "kg m^2", src="bm")
    aerosonde_Jz: float = _p(1.759, "kg m^2", src="bm")
    aerosonde_Jxz: float = _p(0.1204, "kg m^2", src="bm")
    e_oswald: float = _p(0.9, "", src="bm")
    # longitudinal
    C_L_0: float = _p(0.23, "", src="bm")
    C_L_alpha: float = _p(5.61, "1/rad", src="bm")
    C_L_q: float = _p(7.95, "1/rad", src="bm")
    C_L_delta_e: float = _p(0.13, "1/rad", src="bm")
    C_D_delta_e: float = _p(0.0135, "1/rad", src="bm", used=False,
                            note="sec. 11 an (ruled Dec 20 2026): the 6-DOF drag is the "
                                 "parabolic polar on total C_L, as in the 3-DOF model; "
                                 "this linear term (negative drag for up-elevator) is dropped")
    C_m_0: float = _p(0.0135, "", src="bm")
    C_m_alpha: float = _p(-2.74, "1/rad", src="bm")
    C_m_q: float = _p(-38.21, "1/rad", src="bm")
    C_m_delta_e: float = _p(-0.99, "1/rad", src="bm")
    stall_blend_M: float = _p(50.0, "", src="bm")
    stall_alpha0: float = _p(0.47, "rad", src="bm", used=False,
                             note="sec. 11 ao (ruled Dec 20 2026): at 27 deg the 6-DOF lift "
                                  "rises past C_L_max (reached at 12 deg); the blend centre "
                                  "is derived from C_L_max instead: derived()['stall_alpha0']")
    C_D_p_aerosonde: float = _p(0.043, "", src="bm", used=False,
                                note="kept for the record. With it the public "
                                     "speeds and power do not close: "
                                     "see derived()['C_D_p']")
    C_L_max: float = _p(1.4, "", assumed=(1.2, 1.6),
                        note="the Aerosonde set has no C_L,max; sets stall speed")
    # lateral
    C_Y_beta: float = _p(-0.98, "1/rad", src="bm")
    C_Y_delta_a: float = _p(0.075, "1/rad", src="bm")
    C_Y_delta_r: float = _p(0.19, "1/rad", src="bm")
    C_ell_beta: float = _p(-0.13, "1/rad", src="bm")
    C_ell_p: float = _p(-0.51, "1/rad", src="bm")
    C_ell_r: float = _p(0.25, "1/rad", src="bm")
    C_ell_delta_a: float = _p(0.17, "1/rad", src="bm")
    C_ell_delta_r: float = _p(0.0024, "1/rad", src="bm")
    C_n_beta: float = _p(0.073, "1/rad", src="bm")
    C_n_p: float = _p(0.069, "1/rad", src="bm")
    C_n_r: float = _p(-0.095, "1/rad", src="bm")
    C_n_delta_a: float = _p(-0.011, "1/rad", src="bm")
    C_n_delta_r: float = _p(-0.069, "1/rad", src="bm")


# --------------------------------------------------------------- propulsion
@dataclass
class Propulsion:
    eta_prop: float = _p(0.80, "", assumed=(0.75, 0.85), note="propulsive efficiency")
    lapse_exponent: float = _p(0.7, "", assumed=(0.5, 0.9),
                               note="available power = P_max (rho/rho_0)^n")
    bsfc: float = _p(0.36 / 3.6e6, "kg/J", assumed=(0.30 / 3.6e6, 0.40 / 3.6e6),
                     note="0.36 kg/kWh (about 0.59 lb/shp/h), generic small turboprop")
    closure_mass_fraction: float = _p(0.5, "", assumed=(0.0, 1.0),
                                      note="drag closure solved at MTOW minus "
                                           "this fraction of full fuel")


# ------------------------------------------------------------------- limits
@dataclass
class Limits:
    bank_standard: float = _p(30 * DEG, "rad", assumed=(25 * DEG, 35 * DEG))
    bank_steep: float = _p(45 * DEG, "rad", assumed=(40 * DEG, 50 * DEG))
    bank_max: float = _p(60 * DEG, "rad", assumed=(50 * DEG, 65 * DEG))
    load_factor_max: float = _p(2.5, "g", assumed=(2.0, 3.5))
    stall_margin: float = _p(1.2, "", assumed=(1.15, 1.3),
                             note="minimum airspeed = margin * stall speed at "
                                  "current bank")
    tau_phi: float = _p(1.0, "s", assumed=(0.5, 2.0), note="3-DOF bank lag")
    tau_V: float = _p(8.0, "s", assumed=(5.0, 15.0), note="3-DOF airspeed lag")
    aileron_max: float = _p(25 * DEG, "rad", assumed=(20 * DEG, 30 * DEG))
    elevator_max: float = _p(25 * DEG, "rad", assumed=(20 * DEG, 30 * DEG))
    rudder_max: float = _p(25 * DEG, "rad", assumed=(20 * DEG, 30 * DEG))
    surface_rate_max: float = _p(60 * DEG, "rad/s", assumed=(40 * DEG, 100 * DEG))
    servo_tau: float = _p(0.05, "s", assumed=(0.02, 0.1))
    throttle_rate_max: float = _p(0.5, "1/s", assumed=(0.2, 1.0))


# --------------------------------------------------------------- atmosphere
@dataclass
class Atmosphere:
    altitude: float = _p(20000 * FT, "m", assumed=(15000 * FT, 25000 * FT),
                         note="mission and tactical altitude; the spec fixes "
                              "altitude but not its value")
    rho_0: float = _p(1.225, "kg/m^3", src="isa")
    T_0: float = _p(288.15, "K", src="isa")
    lapse_rate: float = _p(0.0065, "K/m", src="isa")
    # Dryden, medium/high altitude (> 2000 ft), MIL-F-8785C form:
    #   H_u = s_u sqrt(2 L_u / (pi V)) / (1 + (L_u/V) s)
    #   H_v = s_v sqrt(L_v / (pi V)) (1 + sqrt3 (L_v/V) s) / (1 + (L_v/V) s)^2
    #   H_w likewise with L_w.
    dryden_L: float = _p(1750 * FT, "m", src="mil8785c", note="L_u = L_v = L_w")
    poe_altitudes_ft: tuple = _p((500.0, 1750.0, 3750.0, 7500.0, 15000.0, 25000.0,
                                  35000.0, 45000.0), "ft", src="mil8785c")
    poe_light_fps: tuple = _p((6.6, 6.9, 7.4, 6.7, 4.6, 2.7, 0.4, 0.0), "ft/s",
                              src="mil8785c", note="probability of exceedance 1e-2")
    poe_moderate_fps: tuple = _p((8.6, 9.6, 10.6, 10.1, 8.0, 6.6, 5.0, 4.2), "ft/s",
                                 src="mil8785c", note="probability of exceedance 1e-3")


# ---------------------------------------------------------------- wind shear
@dataclass
class Microburst:
    """Oseguera-Bowles cells (N9). See mathematical_model.md sec. 3.3 for why
    they sit on the approach to base by default."""
    scope: str = _p("approach", setting="R1 ruling, Dec 18 2026 (model sec. 3.3)",
                    note="'approach': cells on the low-altitude return leg; "
                         "'aloft': downdraft cores at mission altitude")
    radius: float = _p(1000.0, "m", assumed=(600.0, 1500.0), note="downdraft radius R")
    outflow_depth: float = _p(200.0, "m", assumed=(100.0, 400.0), note="z*")
    depth_ratio: float = _p(12.5, "", src="ob88",
                            note="z* / epsilon, fixed by the paper (ruling cq); 30 m was "
                                 "assumed before N9, a ratio of 6.7 the model does not have")
    max_outflow: float = _p(15.0, "m/s", assumed=(8.0, 25.0),
                            note="sets the scale lambda")
    f_factor_alert: float = _p(0.105, "", src="bowles-f",
                               note="hazard level of F averaged over f_length; the public "
                                    "NASA and FAA figure (ruling cq)")
    f_length: float = _p(1000.0, "m", src="bowles-f", note="averaging length of the alert level")


# ------------------------------------------------------------------- sensors
@dataclass
class Sensors:
    gps_pos_std: float = _p(5.0, "m", setting="spec, Sensors table")
    gps_vel_std: float = _p(0.2, "m/s", setting="spec, Sensors table")
    gps_rate: float = _p(1.0, "Hz", assumed=(1.0, 5.0))
    airspeed_scale_max: float = _p(0.04, "", setting="spec, Sensors table",
                                   note="k ~ U(-max, max); V_meas = (1 + k) V")
    airspeed_noise: float = _p(0.5, "m/s", setting="spec, Sensors table")
    heading_bias_max: float = _p(3 * DEG, "rad", setting="spec, Sensors table",
                                 note="b ~ U(-max, max); psi_meas = psi + b")
    heading_noise: float = _p(0.5 * DEG, "rad", setting="spec, Sensors table")
    air_rate: float = _p(10.0, "Hz", assumed=(5.0, 20.0))
    inertial_rate_noise: float = _p(0.002, "rad/s", assumed=(0.0005, 0.01))
    inertial_accel_noise: float = _p(0.05, "m/s^2", assumed=(0.01, 0.2))
    inertial_drift_tau: float = _p(600.0, "s", assumed=(300.0, 3600.0))
    inertial_drift_std: float = _p(0.001, "rad/s", assumed=(0.0002, 0.005),
                                   note="stationary std of the Gauss-Markov rate drift")
    attitude_noise: float = _p(0.2 * DEG, "rad", assumed=(0.05 * DEG, 1 * DEG))
    flow_rel_std: float = _p(0.05, "", setting="spec, Sensors table",
                             note="per-axis std = 5% of airspeed")
    flow_interval: float = _p(2.0, "s", assumed=(1.0, 5.0))
    flow_dropout: float = _p(0.0, "", setting="spec, sweep 0 / 0.2 / 0.5")
    flow_max_bank: float = _p(35 * DEG, "rad", assumed=(25 * DEG, 45 * DEG),
                              note="no flow above this bank (spec: high bank "
                                   "interrupts optical flow)")
    landmark_std: float = _p(30.0, "m", setting="spec, Sensors table")
    landmark_interval: float = _p(5.0, "s", assumed=(1.0, 10.0))
    landmark_range: float = _p(2000.0, "m", setting="spec, Sensors table")
    camera_pd: float = _p(0.85, "", setting="spec, Sensors table")
    camera_pfa: float = _p(0.02, "", setting="spec, Sensors table")
    camera_swath: float = _p(1000.0, "m", assumed=(500.0, 1500.0),
                             note="chosen so a racetrack covers a 3 km cell "
                                  "in about 2.5 min at cruise")
    camera_look_interval: float = _p(5.0, "s", assumed=(2.0, 10.0))
    traffic_range_std: float = _p(50.0, "m", setting="spec, Sensors table")
    traffic_bearing_std: float = _p(1 * DEG, "rad", setting="spec, Sensors table")
    traffic_elevation_std: float = _p(1 * DEG, "rad", setting="sec. 11 bl (ruled Dec 22 "
                                      "2026): the spec's sensor has no height")
    traffic_max_range: float = _p(10000.0, "m", setting="spec, Sensors table")
    traffic_half_fov: float = _p(110 * DEG, "rad", setting="spec, Sensors table")
    traffic_rate: float = _p(1.0, "Hz", setting="spec, Sensors table")
    traffic_pd_near: float = _p(0.99, "", assumed=(0.95, 1.0))
    traffic_pd_far: float = _p(0.5, "", assumed=(0.3, 0.8),
                               note="Pd falls linearly from near to far over range")


# ------------------------------------------------------------------ scenario
@dataclass
class Scenario:
    area: float = _p(60000.0, "m", setting="spec, Scenario")
    cells: int = _p(20, "", setting="spec, Scenario")
    jammed_zones: tuple = _p((1, 2), "", setting="spec, Scenario")
    jammed_size: tuple = _p((15000.0, 25000.0), "m", setting="spec, Scenario")
    threat_zones: tuple = _p((2, 4), "", setting="spec, Scenario")
    threat_radius: tuple = _p((4000.0, 8000.0), "m", setting="spec, Scenario")
    landmarks: tuple = _p((3, 6), "", setting="spec, Scenario",
                          note="at least 2 inside jammed zones")
    targets: tuple = _p((4, 8), "", setting="spec, Scenario")
    wind_speed: tuple = _p((0.0, 25.0), "m/s", setting="spec, Scenario")
    intruders: tuple = _p((0, 3), "", setting="spec, Scenario")
    turbulence: str = _p("light", setting="spec, Environment: light or moderate")
    cell_sweep_time: float = _p(220.0, "s", assumed=(180.0, 260.0),
                                note="racetrack over one 3 km cell at cruise: 3 lanes "
                                     "with run-outs and 45 deg turns took 219 s in the "
                                     "N1 demo (R1 guessed 150 s)")
    transit_allowance: float = _p(2.0, "", assumed=(1.0, 3.0),
                                  note="budget adds this many area diagonals of "
                                       "transit at cruise")
    coverage_fraction: float = _p(0.25, "", setting="R1 ruling, Dec 18 2026: one "
                                  "aircraft's share of a multi-aircraft search "
                                  "(the spec's 0.70 is the whole area)",
                                  note="share of the area the on-station budget "
                                       "can search in calm air; see "
                                       "mathematical_model.md sec. 10")


# ----------------------------------------------------------- navigation EKF
@dataclass
class NavFilter:
    wind_tau: float = _p(600.0, "s", assumed=(300.0, 1800.0),
                         note="the wind state is a random walk with intensity "
                              "2 wind_std^2 / wind_tau (the short-time limit of a "
                              "Gauss-Markov process whose mean is unknown)")
    wind_std: float = _p(0.1, "m/s", assumed=(0.0, 2.0),
                         note="slow drift allowed in the steady wind. The truth "
                              "holds the steady wind fixed, so any drift allowance "
                              "only makes the filter conservative (2.0 gave a wind "
                              "NEES of 0.4 per state inside zones, N2). Raise it "
                              "with the spatially varying wind sweep")
    bias_rw: float = _p(1e-5, "rad/sqrt(s)", assumed=(1e-6, 1e-4))
    scale_rw: float = _p(1e-6, "1/sqrt(s)", assumed=(1e-7, 1e-5))
    init_wind_std: float = _p(10.0, "m/s", assumed=(5.0, 15.0),
                              note="only before the first GPS velocity")
    predict_dt: float = _p(0.5, "s", assumed=(0.1, 1.0),
                           note="prediction interval; air data and heading are "
                                "averaged over it")
    turbulence_assumed: str = _p("light", setting="N2: the filter assumes light "
                                 "turbulence when it inflates its noise for gusts")
    gps_vel_interval: float = _p(1.0, "s", assumed=(1.0, 10.0),
                                 note="how often GPS velocity is used")
    init_pos_std: float = _p(10.0, "m", assumed=(5.0, 50.0),
                             note="at the base, from GPS")
    nees_band: float = _p(0.95, "", setting="spec, N2")


# -------------------------------------------------------------- search map
@dataclass
class Search:
    sub_per_cell: int = _p(6, "", assumed=(4, 10),
                           note="sub-cells per cell side (500 m at 6). Each cell holds "
                                "a categorical over absent / which sub-cell, so repeated "
                                "overlapping looks are not counted as fresh evidence "
                                "(model sec. 5.2)")
    gh_nodes: int = _p(9, "", assumed=(5, 15),
                       note="Gauss-Hermite nodes per axis for attribution under the "
                            "position belief")
    reach_sigmas: float = _p(4.5, "", assumed=(3.5, 6.0),
                             note="sub-cells beyond this many position sigmas plus the "
                                  "footprint radius are not touched by a look")


# ---------------------------------------------------------------- planning
@dataclass
class Mission:
    horizon: int = _p(3, "", setting="spec, Mission level")
    beam_width: int = _p(50, "", setting="spec, Mission level")
    gamma: float = _p(64.0, "", assumed=(1.0, 128.0),
                      note="sec. 11 ab (ruled Dec 18 2026): 64, up from the maze's 4. "
                           "At 4, q(pi) spread over about 1,200 of 1,600 plans and the "
                           "action marginal followed the average continuation, not the "
                           "best plan (7 of 14 decisions in the demo's zigzag)")
    orbit_bank: float = _p(45 * DEG, "rad", assumed=(30 * DEG, 50 * DEG),
                           note="the spec's 'about 1 min' orbit at cruise "
                                "needs about 46 deg; 30 deg takes about 2 min")
    covariance_step: float = _p(5.0, "s", assumed=(1.0, 10.0),
                                note="step of the planner's covariance rollout")
    covariance_max_turn: float = _p(10 * DEG, "rad", assumed=(5 * DEG, 30 * DEG),
                                    note="a planner step also closes after this much "
                                         "heading change: 5 s steps through a 45 deg "
                                         "orbit overstated its calibration information "
                                         "by 14% (N4 tier-2 test)")
    confirm_threshold: float = _p(0.95, "", setting="spec, Mission level")
    pref_confirm: float = _p(3.0, "nats", assumed=(1.0, 6.0))
    detect_new_only: bool = _p(True, setting="sec. 11 aj (ruled Dec 19 2026): U_detect counts "
                               "only mass not yet truly detected (SearchMap.U); False is ad "
                               "as first built, which paid again for re-finding a target")
    pref_detect: float = _p(3.0, "nats", assumed=(0.0, 6.0),
                            note="sec. 11 ad (ruled Dec 18 2026): per unit of expected "
                                 "probability mass found, for every agent. 0 is the "
                                 "spec's baselines, which see value only in confirmations")
    cost_threat_per_min: float = _p(2.0, "nats/min", assumed=(0.5, 5.0),
                                    note="used only when hazards.pricing = 'flat' (N5)")
    cost_fuel_short: float = _p(50.0, "nats", assumed=(20.0, 200.0),
                                note="used only when hazards.pricing = 'flat' (N5)")
    cost_reserve_used: float = _p(50.0, "nats", assumed=(20.0, 200.0),
                                  note="sec. 11 cn (ruled Dec 23 2026): for landing with the "
                                       "whole reserve used, on top of the price of landing "
                                       "short at all; in proportion below that. 0 reproduces "
                                       "N4 to N8, where every plan below the reserve cost the same")
    cost_time_per_min: float = _p(0.05, "nats/min", assumed=(0.0, 0.2),
                                  note="used only when time_cost = 'constant' (N4)")
    time_cost: str = _p("derived", setting="sec. 11 z (ruled Dec 18 2026): 'derived' "
                        "charges a fuel shadow price and timeliness, each its own "
                        "term; 'constant' is cost_time_per_min and reproduces N4")
    return_forfeit: bool = _p(True, setting="sec. 11 ag (ruled Dec 18 2026): a plan that "
                              "returns is charged the stake it abandons")
    cell_value_threat: bool = _p(True, setting="sec. 11 am (ruled Dec 20 2026): a cell's "
                                 "one-sweep value (V_togo, the shadow price, the stake) is "
                                 "charged the threat exposure of sweeping it, at "
                                 "the price plans inside the horizon pay (hazard_price); False "
                                 "counts threat-covered cells at full value")
    togo_charges_sweep: bool = _p(True, setting="sec. 11 ah (ruled Dec 18 2026): V_togo charges "
                                  "the promised sweep its own cell_sweep_time at the decision's "
                                  "rates; False is the H5.5 behaviour (deferral was free)")
    return_margin_sweeps: float = _p(1.0, "sweeps", setting="sec. 11 ag (ruled Dec 18 2026): "
                                     "this many sweeps' fuel is held back from the stake, so "
                                     "returning becomes free that much before the reserve")
    timeliness: bool = _p(True, setting="sec. 11 z (ruled Dec 18 2026): unswept cells "
                          "lose value with half-life timeliness_half_life")
    timeliness_mode: str = _p("discount", setting="sec. 11 ai (ruled Dec 19 2026): 'discount' discounts each gain by 2^(-t/tau) at the "
                              "time it is collected; 'rate' is z as built, a per-minute charge "
                              "(ln 2 / tau) x stake, which exceeded the attainable collection "
                              "rate on generated maps")
    timeliness_half_life: float = _p(7200.0, "s", assumed=(3600.0, 43200.0),
                                     note="a stated preference, not derived from fuel: "
                                          "a minute of delay costs (ln 2 / tau) x the "
                                          "value of the sweeps the fuel still affords")
    commit_bonus: float = _p(6.4, "nats", assumed=(0.0, 12.8),
                             note="sec. 11 aa and ab (ruled Dec 18 2026): ln E for plans "
                                  "that begin with the previous plan's next primitive. A "
                                  "new plan must beat continuing by commit_bonus / gamma "
                                  "in G: 0.1 nats at 6.4 and gamma 64. 0 reproduces N4 "
                                  "selection (at gamma 4)")
    threat_dwell_limit: float = _p(300.0, "s", assumed=(60.0, 600.0),
                                   note="mission failure when exceeded")
    fuel_reserve: float = _p(0.10, "", assumed=(0.05, 0.2),
                             note="share of the budget that must remain at landing")
    # --- N4: primitive geometry (shared by the planner and the executor)
    path_dt: float = _p(1.0, "s", assumed=(0.5, 2.0),
                        note="integration step of planned primitive paths")
    goto_bank: float = _p(30 * DEG, "rad", assumed=(25 * DEG, 35 * DEG),
                          note="bank cap when flying to a point (standard bank)")
    arrive_radius: float = _p(400.0, "m", assumed=(200.0, 800.0),
                              note="a fly-to-point primitive ends this close to its "
                                   "target, by the belief mean")
    return_runout: float = _p(2.5, "turn radii", assumed=(2.0, 3.0),
                              note="sec. 11 co (ruled Dec 23 2026): when the base is inside a "
                                   "turning circle, Return flies level until this far from it "
                                   "before turning back. At ruling al's 2, which every other "
                                   "primitive keeps and which reproduces N4 to N8, a strong wind "
                                   "could carry the turn past the base again and again")
    sweep_lane_offset: float = _p(1100.0, "m", assumed=(900.0, 1300.0),
                                  note="outer lanes sit this far either side of the cell "
                                       "centre (N1 demo geometry, 219 s per cell)")
    sweep_runout: float = _p(2000.0, "m", assumed=(1500.0, 2500.0),
                             note="a lane ends this far past the cell centre")
    sweep_approach: float = _p(2500.0, "m", assumed=(2000.0, 3500.0),
                               note="the sweep starts at this distance before the "
                                    "centre on the first lane's line")
    landmark_min_dist: float = _p(1000.0, "m", assumed=(500.0, 2000.0),
                                  note="Landmark is pruned when the nearest landmark is "
                                       "already this close")
    exit_margin: float = _p(1500.0, "m", assumed=(500.0, 3000.0),
                            note="Exit flies to this far beyond the nearest zone edge")
    primitive_timeout: float = _p(1800.0, "s", assumed=(900.0, 3600.0),
                                  note="guard: a primitive longer than this is ended")
    # --- N4: scoring
    threat_qmc_points: int = _p(256, "", assumed=(64, 1024),
                                note="fixed scrambled-Sobol normal points for P(inside a "
                                     "threat zone); 7x7 Gauss-Hermite erred by up to 0.15 "
                                     "on the disk's edge (sec. 11 x)")
    search_mc_samples: int = _p(1024, "", assumed=(256, 4096),
                                note="scrambled Sobol outcome draws per state for a "
                                     "cell's joint information over a plan's looks "
                                     "(sec. 11 s; 1 to 3% error measured in N4)")
    ig_drift_resolution: float = _p(250.0, "m", assumed=(100.0, 1000.0),
                                    note="IG_nav values calibration only down to the "
                                         "accuracy that changes position by this much "
                                         "over ig_dwell (sec. 11 w)")
    ig_dwell: float = _p(1200.0, "s", assumed=(600.0, 3600.0),
                         note="the zone stay that sets the IG_nav resolution")
    value_to_go: bool = _p(True, setting="sec. 11 v (accepted Dec 18 2026): terminal "
                           "value past the horizon; False is the ablation")
    exact_looks: int = _p(12, "", assumed=(8, 14),
                          note="cells reached by at most this many looks are "
                               "enumerated exactly (2^n outcomes)")
    sigma_bucket_min: float = _p(10.0, "m", assumed=(5.0, 25.0),
                                 note="smallest sigma bucket of the sweep coverage "
                                      "templates; buckets double up to 5120 m")


# ---------------------------------------------------------------- hazards
@dataclass
class Hazards:
    """The shared cost table (sec. 11 be, ruled Dec 21 2026; model sec. 9). Every
    level prices a hazard as P(loss) x (A + S): A the aircraft, S the planner's
    stake, the value of the sweeps its fuel still affords. `hazard_price` is the
    only place that turns this table into nats."""
    pricing: str = _p("scaled", setting="sec. 11 be (ruled Dec 21 2026): 'scaled' is "
                      "P(loss) x (A + S); 'flat' is the three unrelated prices N4 to N6 "
                      "flew with, and reproduces them exactly")
    aircraft_value: float = _p(50.0, "nats", assumed=(20.0, 200.0), note="A")
    threat_loss_per_min: float = _p(0.04, "1/min", assumed=(0.01, 0.10),
                                    note="chance of losing the aircraft per minute inside "
                                         "a threat zone; 2.0 nats/min at S = 0")
    los_weight: float = _p(0.6, "", assumed=(0.2, 1.0),
                           note="a loss of separation as a share of a loss of the "
                                "aircraft; 30 nats at S = 0. A stated preference about "
                                "near misses, not a collision probability")


# --------------------------------------------------------------- traffic IMM
@dataclass
class Traffic:
    """N8: the tracker's motion model of an intruder (model sec. 5.3)."""
    turn_rate: float = _p(3 * DEG, "rad/s", assumed=(1.5 * DEG, 4 * DEG),
                          note="omega_0 of the two turn modes; 3 deg/s is a common "
                               "standard-rate turn")
    accel_noise: float = _p(0.5, "m/s^1.5", assumed=(0.1, 2.0),
                            note="white horizontal acceleration, every mode")
    vz_tau: float = _p(5.0, "s", assumed=(2.0, 15.0),
                       note="time constant of vertical speed, every mode")
    vz_level_std: float = _p(0.5, "m/s", assumed=(0.1, 1.5),
                             note="stationary vertical speed in the three level modes")
    vz_climb_std: float = _p(8.0, "m/s", assumed=(4.0, 15.0),
                             note="stationary vertical speed in the climb-or-descend mode: "
                                  "one mode covers both signs")
    sojourn: float = _p(40.0, "s", assumed=(20.0, 120.0),
                        note="expected time in a mode, the minimum dwell included")
    init_speed_std: float = _p(70.0, "m/s", assumed=(40.0, 120.0),
                               note="per horizontal axis, before the second return")
    init_vz_std: float = _p(5.0, "m/s", assumed=(2.0, 10.0))
    gate: float = _p(16.27, "", assumed=(11.34, 21.11),
                     note="squared Mahalanobis gate, 3 degrees of freedom: 99.9%")
    drop_after: float = _p(20.0, "s", assumed=(10.0, 60.0),
                           note="a track with no return for this long is dropped")


@dataclass
class Encounters:
    """N8: the simulated traffic (world/traffic.py), hidden from the agent. The
    turn rate, separation and plan horizon are shared with Traffic and Tactical."""
    speed: tuple = _p((60.0, 120.0), "m/s", setting="batch 1, proposed (sec. 11 bx)")
    climb_rate: float = _p(10.0, "m/s", assumed=(5.0, 15.0), note="either sign")
    climb_tau: float = _p(3.0, "s", assumed=(1.0, 6.0), note="lag onto the climb rate")
    altitude_band: float = _p(600.0, "m", assumed=(300.0, 1500.0),
                              note="a climb beyond this far from mission altitude turns back")
    dwell_mean: float = _p(40.0, "s", assumed=(20.0, 120.0),
                           note="mean time in an intent: tactical.intent_dwell_min plus an "
                                "exponential remainder")
    closest_time: tuple = _p((25.0, 60.0), "s", setting="sec. 11 bx: when an "
                             "intruder that held straight would be closest")
    miss_max: float = _p(4000.0, "m", setting="sec. 11 bx (proposed): its largest miss distance")
    height_max: float = _p(300.0, "m", setting="sec. 11 bx (proposed): largest height "
                           "difference at the start")
    first_loss_min: float = _p(20.0, "s", setting="sec. 11 bx: no intent loses "
                               "separation sooner than this")
    loss_share: tuple = _p((0.375, 0.625), "", setting="sec. 11 bx (proposed), for bk: share "
                           "of intents that would lose separation if the aircraft held "
                           "course, as near a coin flip as the five futures allow")
    window: float = _p(60.0, "s", setting="sec. 11 bx (proposed): how far ahead the shares look")
    duration: float = _p(120.0, "s", setting="sec. 11 bx (proposed): length of one encounter run")
    companions: tuple = _p((1, 2), "", setting="sec. 11 ck: further intruders in each "
                           "encounter of the scored set, even odds")
    regions: int = _p(3, "", setting="sec. 11 by (proposed): regions per side of the area")
    busy_regions: int = _p(4, "", setting="sec. 11 cj (proposed); 3 in by")
    rate_busy: float = _p(24.0, "1/h", setting="sec. 11 cj (proposed): encounters per hour "
                          "flown in a busy region; 12 in by, too few in the first pilot")
    rate_quiet: float = _p(1.0, "1/h", setting="sec. 11 by: the mission level's prior mean")
    despawn_range: float = _p(15000.0, "m", assumed=(12000.0, 20000.0))
    despawn_age: float = _p(300.0, "s", assumed=(180.0, 600.0))


@dataclass
class Tactical:
    decision_period: float = _p(1.5, "s", setting="spec, Tactical (1 to 2 s)")
    segment: float = _p(10.0, "s", setting="spec, Tactical")
    horizon: int = _p(3, "", setting="spec, Tactical")
    climb_step: float = _p(200.0, "m", setting="sec. 11 bh (ruled Dec 21 2026): the spec's "
                           "150 m ends on the 150 m separation line; 200 m is past it in "
                           "8.4 to 9.0 s, inside one segment")
    sep_horizontal: float = _p(2000.0, "m", setting="spec, Tactical")
    sep_vertical: float = _p(150.0, "m", setting="spec, Tactical")
    risk_samples: int = _p(200, "", assumed=(100, 1000))
    cost_los: float = _p(30.0, "nats", assumed=(10.0, 100.0),
                         note="used only when hazards.pricing = 'flat'")
    encounter_prior_a: float = _p(1.0, "", assumed=(0.5, 2.0), note="Gamma shape")
    encounter_prior_b: float = _p(3600.0, "s", assumed=(1800.0, 7200.0), note="Gamma rate")
    encounter_prior_cost: float = _p(1.0, "nats", assumed=(0.3, 3.0),
                                     note="expected deviation and fuel of one encounter before "
                                          "any, held with the weight of one encounter")
    encounter_prior_loss: float = _p(0.05, "", assumed=(0.02, 0.15),
                                     note="chance that an encounter ends in a loss of "
                                          "separation, before any (sec. 11 ci)")
    encounter_prior_loss_n: float = _p(20.0, "", assumed=(5.0, 50.0),
                                       note="encounters that prior is worth. A loss is rare and "
                                            "dear: with a weight of one, a single loss made "
                                            "every region look not worth flying")
    encounter_returns: int = _p(3, "", setting="sec. 11 cg (proposed): returns before a track "
                                "counts as an encounter")
    encounter_gap: float = _p(120.0, "s", assumed=(60.0, 300.0),
                              note="tracks closer in time than this belong to one meeting, "
                                   "which counts its largest number of tracks at once: an "
                                   "intruder lost and found again is not a new one")
    engage_risk: float = _p(0.01, "", assumed=(0.002, 0.05),
                            note="in missions the tactical planner runs only when keeping to "
                                 "the path risks at least this chance of losing separation")
    rejoined: float = _p(300.0, "m", assumed=(100.0, 600.0),
                         note="within this of the path the mission level flies again")
    path_ahead: float = _p(60.0, "s", assumed=(40.0, 120.0),
                           note="how much of the mission's path is handed down")
    allowance_floor: float = _p(0.25, "", assumed=(0.1, 0.5),
                                note="share of the deviation allowance left when fuel is short")
    intent_dwell_min: float = _p(20.0, "s", assumed=(10.0, 60.0))
    plan_dt: float = _p(0.5, "s", setting="sec. 11 ca (proposed): the planner's flight "
                        "step; within 25 m and 11 m of height of the 0.1 s step over 30 s")
    speed_step: float = _p(12.0, "m/s", assumed=(5.0, 20.0), note="the slow and fast plans")
    path_lookahead: float = _p(2000.0, "m", assumed=(1000.0, 4000.0),
                               note="how gently 'continue' rejoins the path")
    path_allowance: float = _p(1500.0, "m", assumed=(500.0, 4000.0),
                               note="RMS distance off the path that costs 1 nat")
    height_allowance: float = _p(400.0, "m", assumed=(200.0, 1000.0),
                                 note="RMS height off the path that costs 1 nat")
    fuel_price: float = _p(0.25, "nats/kg", assumed=(0.05, 1.0),
                           note="for encounters flown without a mission level above")
    encounter_stake: float = _p(8.0, "nats", assumed=(0.0, 20.0),
                                note="S for the same; near the stake at the start of a mission")
    commit_margin: float = _p(0.1, "nats", assumed=(0.0, 0.3),
                              note="a plan that changes the primitive being flown must be "
                                   "this much better. Small next to ln 4 = 1.39, the most "
                                   "the information term can pay per track")
    info_samples: int = _p(64, "", setting="model sec. 7: fixed samples per mode")
    rule_range: float = _p(5000.0, "m", assumed=(3000.0, 8000.0),
                           note="the rule-based agent turns away inside this range")


@dataclass
class Reflex:
    rate: float = _p(50.0, "Hz", setting="spec, Reflex (50 to 100 Hz)")
    T_h: float = _p(10.0, "s", setting="spec, Reflex (3 to 10 s); sec. 11 cp: a climb "
                    "needs 7 to 8 s to clear the reflex volume")
    sep_horizontal: float = _p(2200 * FT, "m", src="do365", note="the volume the reflex "
                               "protects (sec. 11 cp), inside the tactical 2 km x 150 m")
    sep_vertical: float = _p(450 * FT, "m", src="do365")
    nmac_horizontal: float = _p(500 * FT, "m", src="do365", note="near mid-air collision: "
                                "reported beside breaches, not acted on")
    nmac_vertical: float = _p(100 * FT, "m", src="do365")
    samples: int = _p(200, "", setting="model sec. 5.4: futures per intent")
    grid_dt: float = _p(0.25, "s", assumed=(0.1, 0.5), note="time step of sampled futures")
    funnel_masses: int = _p(2, "", setting="closure and take-off mass")
    funnel_speeds: tuple = _p((85.0, 100.0, 115.0), "m/s", setting="airspeeds of the funnel "
                              "grid: what the tactical level flies, dodges included")
    funnel_bank: float = _p(45 * DEG, "rad", setting="starting banks 0 and this, either side "
                            "(sec. 11 cv)")
    funnel_rise: float = _p(200.0, "m", setting="starting climbs and descents: this height step, "
                            "the tactical level's own, begun funnel_lead seconds before")
    funnel_lead: float = _p(4.0, "s", assumed=(2.0, 6.0))
    funnel_paths: int = _p(128, "", assumed=(60, 400), note="flights per funnel of this grid")
    detect_range: float = _p(1500.0, "m", setting="spec, Reflex: a detected trigger is an "
                             "intruder measured inside this and closing")
    detect_speed_loss: float = _p(3.0, "m/s", assumed=(1.0, 8.0), note="measured airspeed "
                                  "below the approach speed by this much (sec. 11 cr)")
    share_prior: tuple = _p((1.0, 1.0), "", assumed=((0.5, 0.5), (4.0, 4.0)), note="Beta over the "
                            "share of a region's traffic that is a hazard (sec. 11 cy)")
    tour_meetings: int = _p(24, "", setting="sec. 11 cz: traffic met in one tour")
    tour_shares: tuple = _p((0.7, 0.05), "", assumed=((0.4, 0.0), (0.9, 0.2)), note="true share of "
                            "hazards in the contested and the open region; hidden from the agent")
    tour_onsets: tuple = _p((8.0, 10.0, 12.0), "s", setting="sec. 11 cz")
    level_range: tuple = _p((0.1, 0.9), "", setting="sec. 11 cy: engaging levels the downward "
                            "link may ask for; under 0.1 the habit prior decides anyway")
    shear_prior: float = _p(0.05, "", assumed=(0.005, 0.3), note="P(a cell on this "
                            "approach); the region's prior replaces it in the downward link")
    shear_strengths: tuple = _p((5.0, 10.0, 15.0, 20.0, 25.0, 30.0), "m/s",
                                assumed=((4.0,), (35.0,)), note="cell strengths believed possible")
    shear_radii: tuple = _p((700.0, 1000.0, 1400.0), "m", assumed=((500.0,), (2000.0,)))
    shear_spacing: float = _p(50.0, "m", assumed=(25.0, 100.0), note="grid of cell centres")
    habit_continue: float = _p(3.0, "nats", assumed=(1.0, 6.0))
    pi_0: float = _p(0.0, "", assumed=(0.0, 0.0), note="reflex base precision")
    kappa: float = _p(1.0, "1/nat", assumed=(0.5, 4.0))
    climb_reserve: float = _p(6.0, "m/s", assumed=(3.0, 10.0), note="a climb ends this far above "
                              "the stall margin: levelling off costs about as much")
    idle_p: float = _p(1e-3, "", setting="below this P the second look is skipped; it is far under "
                       "any engaging level")
    theta_default: float = _p(0.05, "", assumed=(0.005, 0.3))
    release_ratio: float = _p(0.3, "", assumed=(0.1, 0.8),
                              note="release threshold = ratio * engage threshold")
    pi_mission: float = _p(1.0, "", assumed=(0.5, 2.0))
    pi_tactical: float = _p(2.0, "", assumed=(1.0, 4.0))


@dataclass
class Approach:
    """N9: the low-altitude leg the wind-shear cells sit on (sec. 11 cr)."""
    glide_slope: float = _p(3 * DEG, "rad", setting="sec. 11 cr: the usual 3 degree path")
    speed_ratio: float = _p(1.3, "", setting="sec. 11 cr: approach speed over stall speed, "
                            "the usual 1.3")
    length: float = _p(5000.0, "m", assumed=(3000.0, 8000.0), note="flown distance")
    end_height: float = _p(30.0, "m", assumed=(15.0, 60.0), note="the leg ends this high")


# ------------------------------------------------------------- 6-DOF (N7)
@dataclass
class SixDOF:
    """N7: integrator, autopilot loop design and the emergency repertoire.
    Rulings an to au (mathematical_model.md sec. 11). The autopilot is
    successive loop closure (Beard-McLain ch. 6): gains are computed from the
    model's own transfer-function coefficients at a design point, from the
    natural frequencies and damping below, and scheduled with dynamic pressure."""
    integrator: str = _p("rk4", setting="sec. 11 as (ruled Dec 20 2026): RK4 at "
                         "sim.dt_6dof; the energy test decides whether the step is small "
                         "enough")
    va_floor: float = _p(30.0, "m/s", assumed=(20.0, 50.0),
                         note="thrust = power / max(V_a, va_floor); only guards the "
                              "division, far below stall")
    roll_wn: float = _p(3.0, "rad/s", assumed=(1.5, 5.0), note="roll attitude loop")
    roll_zeta: float = _p(0.9, "", assumed=(0.6, 1.2))
    roll_ki: float = _p(0.3, "1/s", assumed=(0.0, 1.0),
                        note="integral on bank error, as a share of kp per second; "
                             "removes the steady rolling moment of a turn")
    roll_int_band: float = _p(5 * DEG, "rad", assumed=(2 * DEG, 15 * DEG),
                              note="the bank integral runs only within this of the target; "
                                   "integrating through the roll-in overshot a 45 deg command "
                                   "by 4 deg, settling over 10 s")
    pitch_wn: float = _p(5.0, "rad/s", assumed=(3.0, 8.0),
                         note="angle-of-attack loop (elevator), designed on the short-period "
                              "transfer function; static elevator comes from moment balance")
    pitch_zeta: float = _p(0.8, "", assumed=(0.6, 1.2))
    load_ki: float = _p(0.03, "rad/(g s)", assumed=(0.0, 0.2),
                        note="integral of load-factor error into the alpha command; removes "
                             "the lift model's small errors (pitch-rate lift, thrust)")
    alt_wn: float = _p(0.3, "rad/s", assumed=(0.1, 0.6),
                       note="altitude loop: commands vertical acceleration, turned into a "
                            "load factor through bank and pitch (sec. 11 ar)")
    alt_zeta: float = _p(1.0, "", assumed=(0.7, 1.5))
    alt_ki: float = _p(0.003, "1/s^3", assumed=(0.0, 0.02),
                       note="integral on altitude error")
    theta_k: float = _p(1.0, "1/s", assumed=(0.3, 3.0),
                        note="pitch-hold mode: commanded flight-path rate per radian of pitch "
                             "error")
    speed_wn: float = _p(0.15, "rad/s", assumed=(0.05, 0.5),
                         note="airspeed by throttle; at 0.5 the throttle demand (1.1 per m/s) "
                              "outran the 0.5/s throttle rate limit and limit-cycled")
    speed_zeta: float = _p(1.0, "", assumed=(0.7, 1.5))
    speed_filter_tau: float = _p(5.0, "s", assumed=(2.0, 15.0),
                                 note="low-pass on the airspeed the throttle loop sees; "
                                      "unfiltered, it chased gusts (3 m/s swung the throttle "
                                      "through its whole range) and sat on its rate limit")
    beta_kp: float = _p(2.0, "", assumed=(0.5, 5.0),
                        note="rudder per radian of sideslip (sec. 11 ar: sideslip hold)")
    beta_ki: float = _p(1.0, "1/s", assumed=(0.0, 3.0))
    yaw_damper: float = _p(1.0, "s", assumed=(0.0, 3.0),
                           note="rudder per rad/s of washed-out yaw rate")
    yaw_washout: float = _p(2.0, "s", assumed=(0.5, 5.0))
    # repertoire (sec. 11 aq: built in N7; the reflex logic that picks one is N9)
    pullup_pitch_max: float = _p(25 * DEG, "rad", assumed=(15 * DEG, 35 * DEG),
                                 note="pull up flies max load factor until this pitch, "
                                      "then holds it")
    descend_pitch: float = _p(-8 * DEG, "rad", assumed=(-15 * DEG, -4 * DEG))
    shear_pitch: float = _p(15 * DEG, "rad", assumed=(10 * DEG, 20 * DEG),
                            note="wind-shear escape pitch target")
    funnel_T: float = _p(10.0, "s", setting="spec, Reflex: T_h is 3 to 10 s; funnels "
                         "cover the longest")
    funnel_dt: float = _p(0.25, "s", assumed=(0.1, 0.5), note="funnel sample interval")
    funnel_warmup: float = _p(3.0, "s", assumed=(1.0, 10.0),
                              note="turbulent flight on Continue before a maneuver "
                                   "starts, so the start state carries gust response")
    funnel_runs: int = _p(400, "", assumed=(200, 2000))
    funnel_quantile: float = _p(0.99, "", assumed=(0.95, 0.999),
                                note="simultaneous radius: this quantile of each build "
                                     "run's largest Mahalanobis distance over the funnel")
    funnel_floor: float = _p(1.0, "m", assumed=(0.1, 5.0),
                             note="added to each axis std, so the start is not singular")
    funnel_turbulence: str = _p("moderate", setting="sec. 11 at (ruled Dec 20 2026): "
                                "funnels are built under moderate turbulence; coverage is "
                                "also checked under light and in calm air")


# ---------------------------------------------------------------- simulation
@dataclass
class Sim:
    dt_3dof: float = _p(0.1, "s", setting="spec, Compute (10 Hz)")
    dt_6dof: float = _p(0.01, "s", assumed=(0.005, 0.02))
    seeds: int = _p(50, "", setting="spec, Statistics")
    bootstrap: int = _p(10000, "", assumed=(2000, 20000))


# ------------------------------------------------------------- N5 sweeps (H5.9)
@dataclass
class Sweep:
    """Ruling ak (Dec 19 2026): the spec's sweeps on 90-minute missions, drawn
    from a crossing family in which one jammed zone lies between the base and
    the high-prior region (world/scenario.py generate_crossing)."""
    mission_minutes: float = _p(90.0, "min", setting="ruling ak: the spec's Compute "
                                "section assumes 90 simulated minutes")
    crossing_gap: float = _p(6000.0, "m", setting="ruling ak: base to the zone's near "
                             "side, two cells, as in the generator's base clearance")
    crossing_lateral: float = _p(3000.0, "m", setting="ruling ak: the zone centre is "
                                 "offset sideways from the base axis by up to this much")
    crossing_beyond: float = _p(12000.0, "m", setting="ruling ak, layout 'behind': intel "
                                "bumps sit from the zone centre to this far past its far side")
    crossing_layout: str = _p("inside", setting="ruling ak, revised after the pilot: "
                              "'inside' puts the intel inside the zone and the threats on "
                              "or beyond its edge; 'behind' (first pilot) put the intel "
                              "behind the zone with threats on its core, and the agent "
                              "flanked the zone under GPS")
    crossing_floor: float = _p(0.05, "", setting="ruling ak, layout 'inside': the intel "
                               "floor (generate() uses 0.2); lower so most targets sit "
                               "under the bumps. Targets are still drawn from the prior")
    crossing_bump_sigma: tuple = _p((1.0, 2.0), "cells", setting="ruling ak, layout "
                                    "'inside': bump widths (generate() uses 1.5 to 4 "
                                    "cells, wider than a small zone)")
    crossing_margin: float = _p(3000.0, "m", setting="ruling ak, layout 'inside': intel "
                                "bumps sit at least this far inside the zone's edge")
    zone_sizes: tuple = _p((15000.0, 20000.0, 25000.0), "m",
                           setting="spec, Sweeps: small, medium, large (the spec's "
                                   "15 to 25 km zone range)")
    winds: tuple = _p((0.0, 10.0, 20.0, 25.0), "m/s", setting="spec, Sweeps")
    dropouts: tuple = _p((0.0, 0.2, 0.5), "", setting="spec, Sweeps")
    base_zone: float = _p(20000.0, "m", setting="ruling ak: sweep A holds the medium zone")
    base_dropout: float = _p(0.2, "", setting="ruling ak: sweep A holds 20% dropout (with "
                             "reliable flow, b calibrates in straight flight; rulings n, q)")
    base_wind: float = _p(20.0, "m/s", setting="ruling ak: sweep B holds 20 m/s")
    min_zone_share: float = _p(0.05, "", setting="ruling ak / H5.9: manipulation-check "
                               "floor on the full agent's median share of flight time "
                               "inside the jammed zone")


@dataclass
class Config:
    airframe: Airframe = field(default_factory=Airframe)
    aero: Aero = field(default_factory=Aero)
    propulsion: Propulsion = field(default_factory=Propulsion)
    limits: Limits = field(default_factory=Limits)
    atmosphere: Atmosphere = field(default_factory=Atmosphere)
    microburst: Microburst = field(default_factory=Microburst)
    search: Search = field(default_factory=Search)
    sensors: Sensors = field(default_factory=Sensors)
    scenario: Scenario = field(default_factory=Scenario)
    nav: NavFilter = field(default_factory=NavFilter)
    mission: Mission = field(default_factory=Mission)
    hazards: Hazards = field(default_factory=Hazards)
    traffic: Traffic = field(default_factory=Traffic)
    encounters: Encounters = field(default_factory=Encounters)
    tactical: Tactical = field(default_factory=Tactical)
    reflex: Reflex = field(default_factory=Reflex)
    approach: Approach = field(default_factory=Approach)
    sixdof: SixDOF = field(default_factory=SixDOF)
    sim: Sim = field(default_factory=Sim)
    sweep: Sweep = field(default_factory=Sweep)

    def to_dict(self):
        return asdict(self)

    def provenance(self):
        """[(group.name, value, unit, kind, source/setting/range, note)] for
        every parameter: the table the page and README print."""
        rows = []
        for gf in fields(self):
            group = getattr(self, gf.name)
            for f in fields(group):
                m = f.metadata
                origin = m.get("source") or m.get("setting") or m.get("range")
                rows.append((f"{gf.name}.{f.name}", getattr(group, f.name),
                             m["unit"], m["kind"], origin, m["note"]))
        return rows


# ------------------------------------------------------------- hazard prices
HAZARDS = ("threat_per_min", "loss_of_separation", "fuel_short")


def hazard_price(cfg, hazard, stake=0.0):
    """Nats for one hazard at the planner's stake S (sec. 11 be; model sec. 9):
        threat_per_min       threat_loss_per_min x (A + S), per minute inside
        loss_of_separation   los_weight x (A + S), per loss of separation
        fuel_short           A. The stake is what the remaining fuel can still
                             buy, so in the event itself it is 0
    Under hazards.pricing = 'flat' the stake is ignored and the N5 prices apply."""
    hz = cfg.hazards
    if hazard not in HAZARDS:
        raise ValueError(f"unknown hazard {hazard!r}")
    if hz.pricing == "flat":
        return {"threat_per_min": cfg.mission.cost_threat_per_min,
                "loss_of_separation": cfg.tactical.cost_los,
                "fuel_short": cfg.mission.cost_fuel_short}[hazard]
    if hz.pricing != "scaled":
        raise ValueError(f"unknown hazards.pricing {hz.pricing!r}")
    if not stake >= 0.0:
        raise ValueError(f"stake must be >= 0, got {stake}")
    return {"threat_per_min": hz.threat_loss_per_min * (hz.aircraft_value + stake),
            "loss_of_separation": hz.los_weight * (hz.aircraft_value + stake),
            "fuel_short": hz.aircraft_value}[hazard]


def release1_config():
    """The configuration N4 to N6 were flown with (release 1): flat hazard
    prices, no charge for reserve used (cn), Return's run-out at 2 radii (co).
    Their experiment runners append to, re-fly or check recorded results, so they must not follow the default when it moves."""
    cfg = Config()
    cfg.hazards.pricing = "flat"
    cfg.mission.cost_reserve_used = 0.0
    cfg.mission.return_runout = 2.0
    return cfg


def n8_config():
    """The configuration N8's pilot and scored missions were flown with: before
    rulings cn and co. Their rows are resumable and re-flown, so they stay on it."""
    cfg = Config()
    cfg.mission.cost_reserve_used = 0.0
    cfg.mission.return_runout = 2.0
    return cfg


# ------------------------------------------------------------------ derived
def isa_density(cfg, h):
    a = cfg.atmosphere
    T = a.T_0 - a.lapse_rate * h
    return a.rho_0 * (T / a.T_0) ** (G0 / (287.053 * a.lapse_rate) - 1.0)


def turbulence_sigma(cfg, intensity="light", h=None):
    """MIL-F-8785C Figure 7 intensity at altitude h, linear in altitude."""
    a = cfg.atmosphere
    h_ft = (a.altitude if h is None else h) / FT
    row = a.poe_light_fps if intensity == "light" else a.poe_moderate_fps
    xs = a.poe_altitudes_ft
    if h_ft <= xs[0]:
        return row[0] * FT
    for i in range(len(xs) - 1):
        if h_ft <= xs[i + 1]:
            w = (h_ft - xs[i]) / (xs[i + 1] - xs[i])
            return ((1 - w) * row[i] + w * row[i + 1]) * FT
    return row[-1] * FT


def blended_lift(ae, alpha, alpha0):
    """Beard-McLain C_L(alpha): linear lift blended into a flat plate by a
    sigmoid of steepness stall_blend_M centred at +/- alpha0."""
    import numpy as _np
    a = _np.asarray(alpha, dtype=float)
    M = ae.stall_blend_M
    e1 = _np.exp(_np.clip(-M * (a - alpha0), -50, 50))
    e2 = _np.exp(_np.clip(M * (a + alpha0), -50, 50))
    sig = (1 + e1 + e2) / ((1 + e1) * (1 + e2))
    flat = 2 * _np.sign(a) * _np.sin(a) ** 2 * _np.cos(a)
    return (1 - sig) * (ae.C_L_0 + ae.C_L_alpha * a) + sig * flat, sig


_STALL_CACHE = {}


def stall_alpha0(cfg):
    """Sec. 11 ao: choose the blend centre so the peak of C_L(alpha) is C_L_max.
    Cached on the four coefficients it depends on (derived() is called at
    every mission's start)."""
    import numpy as _np
    from scipy.optimize import brentq
    ae = cfg.aero
    key = (ae.C_L_0, ae.C_L_alpha, ae.stall_blend_M, ae.C_L_max)
    if key not in _STALL_CACHE:
        grid = _np.linspace(0.0, 0.6, 6001)

        def peak_minus(a0):
            return blended_lift(ae, grid, a0)[0].max() - ae.C_L_max
        _STALL_CACHE[key] = brentq(peak_minus, 0.05, 0.5, xtol=1e-12)
    return _STALL_CACHE[key]


def derived(cfg=None):
    """Every quantity computed from parameters, with its formula."""
    cfg = cfg or Config()
    af, ae, pr, li = cfg.airframe, cfg.aero, cfg.propulsion, cfg.limits
    out = {}
    AR = ae.aerosonde_span ** 2 / ae.aerosonde_area
    S = af.span ** 2 / AR
    out["aspect_ratio"] = (AR, "b^2/S of the Aerosonde")
    out["wing_area"] = (S, "span^2 / AR")
    out["chord"] = (S / af.span, "S / span")
    k_ind = 1.0 / (math.pi * ae.e_oswald * AR)
    out["k_induced"] = (k_ind, "1 / (pi e AR)")
    j = ae.aerosonde_mass * ae.aerosonde_span ** 2
    scale = af.mass_mtow * af.span ** 2 / j
    for n in ("Jx", "Jy", "Jz", "Jxz"):
        out[n] = (getattr(ae, "aerosonde_" + n) * scale,
                  "Aerosonde value * (m b^2)_Reaper / (m b^2)_Aerosonde")
    rho = isa_density(cfg, cfg.atmosphere.altitude)
    out["rho"] = (rho, "ISA at mission altitude")
    p_av = af.power_max * (rho / cfg.atmosphere.rho_0) ** pr.lapse_exponent * pr.eta_prop
    out["power_available"] = (p_av, "P_max sigma^n eta_prop")
    m_c = af.mass_mtow - pr.closure_mass_fraction * af.fuel_capacity
    W = m_c * G0
    V = af.v_max_tas
    q = 0.5 * rho * V * V
    CL = W / (q * S)
    # Closure: at full available power, level flight at the public maximum
    # airspeed.  P = q S V (C_D_p + k C_L^2)  ->  solve for C_D_p.
    cdp = p_av / (q * S * V) - k_ind * CL * CL
    out["C_D_p"] = (cdp, "solved so that level flight at v_max_tas uses all "
                         "available power at mission altitude")

    def p_req(v, mass=m_c, n=1.0):
        qq = 0.5 * rho * v * v
        cl = n * mass * G0 / (qq * S)
        return qq * S * v * (cdp + k_ind * cl * cl)

    out["power_cruise_fraction"] = (p_req(af.v_cruise) / p_av,
                                    "P_req(v_cruise) / P_available")
    out["L_over_D_cruise"] = (W * af.v_cruise / p_req(af.v_cruise), "W V / P_req")
    out["fuel_flow_cruise"] = (p_req(af.v_cruise) / pr.eta_prop * pr.bsfc,
                               "P_req / eta_prop * bsfc")
    out["stall_alpha0"] = (stall_alpha0(cfg),
                           "blend centre at which the peak of the blended C_L(alpha) "
                           "equals C_L_max (sec. 11 ao)")
    out["v_stall_mtow"] = (math.sqrt(2 * af.mass_mtow * G0 / (rho * S * ae.C_L_max)),
                           "level, at MTOW")
    out["v_min_power"] = (math.sqrt(2 * W / (rho * S)) * (k_ind / (3 * cdp)) ** 0.25,
                          "minimum-power speed at closure mass")
    for name, phi in (("standard", li.bank_standard), ("steep", li.bank_steep),
                      ("orbit", cfg.mission.orbit_bank)):
        r = af.v_cruise ** 2 / (G0 * math.tan(phi))
        out[f"turn_radius_{name}"] = (r, "V^2 / (g tan phi), air-relative")
        out[f"turn_period_{name}"] = (2 * math.pi * r / af.v_cruise, "2 pi r / V")
    out["turbulence_sigma_light"] = (turbulence_sigma(cfg, "light"), "MIL-F-8785C Fig. 7")
    out["turbulence_sigma_moderate"] = (turbulence_sigma(cfg, "moderate"),
                                        "MIL-F-8785C Fig. 7")
    return out


if __name__ == "__main__":
    cfg = Config()
    for k, (v, how) in derived(cfg).items():
        print(f"{k:28s} {v:12.5g}   {how}")
    kinds = {}
    for row in cfg.provenance():
        kinds[row[3]] = kinds.get(row[3], 0) + 1
    print(kinds)
