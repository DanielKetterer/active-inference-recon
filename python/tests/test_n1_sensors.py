"""N1 acceptance: each sensor's error statistics match its configuration
(bias, scale, noise) over 10,000 samples."""

import math

import numpy as np
import pytest

from config import Config, DEG
from sensors import Truth
from sensors.gps import GPS
from sensors.air_data import AirData
from sensors.heading import Heading, wrap
from sensors.inertial import Inertial
from sensors.optical_flow import OpticalFlow
from sensors.landmark import LandmarkFix
from sensors.camera import Camera
from sensors.traffic import TrafficSensor
from world.scenario import fixture

N = 10000


def std_ok(samples, sigma, rel=0.04):
    return abs(np.std(samples) / sigma - 1) < rel


def mean_ok(samples, mu, sigma):
    return abs(np.mean(samples) - mu) < 4 * sigma / math.sqrt(len(samples))


def truth(t=0.0, x=1000.0, y=2000.0, V=100.0, psi=0.7, phi=0.1, vg=(80.0, 60.0), **kw):
    return Truth(t=t, x=x, y=y, V=V, psi=psi, phi=phi, ground_velocity=np.array(vg), **kw)


def test_gps_noise_matches_config_outside_zones_and_is_absent_inside():
    cfg = Config()
    sc = fixture("calibrate_edge", cfg)
    g = GPS(cfg, sc.zones, np.random.default_rng(1))
    out = np.array([np.r_[g.read(truth(x=5000, y=5000))["position"],
                          g.read(truth(x=5000, y=5000))["velocity"]] for _ in range(N)])
    for j, (mu, sd) in enumerate([(5000, cfg.sensors.gps_pos_std), (5000, cfg.sensors.gps_pos_std),
                                  (80, cfg.sensors.gps_vel_std), (60, cfg.sensors.gps_vel_std)]):
        assert std_ok(out[:, j], sd) and mean_ok(out[:, j], mu, sd)
    assert g.read(truth(x=30000, y=32000)) is None


def test_air_data_scale_and_noise():
    cfg = Config()
    a = AirData(cfg, k=0.031, rng=np.random.default_rng(2))
    v = np.array([a.read(truth(V=100.0)) for _ in range(N)])
    sd = cfg.sensors.airspeed_noise
    assert mean_ok(v, 103.1, sd) and std_ok(v, sd)
    # the scale shows as a slope: at 60 m/s the offset is 60 k, not 100 k
    v60 = np.array([a.read(truth(V=60.0)) for _ in range(N)])
    assert mean_ok(v60, 60 * 1.031, sd)


def test_heading_bias_and_noise():
    cfg = Config()
    b = -2.4 * DEG
    h = Heading(cfg, b, np.random.default_rng(3))
    e = np.array([wrap(h.read(truth(psi=3.1)) - 3.1) for _ in range(N)])   # across the wrap
    sd = cfg.sensors.heading_noise
    assert mean_ok(e, b, sd) and std_ok(e, sd)


def test_inertial_noise_and_drift():
    cfg = Config()
    s = cfg.sensors
    att, force, rates = [], [], []
    for seed in range(N):
        ins = Inertial(cfg, np.random.default_rng(seed), dt=0.1)
        r = ins.read(truth(phi=0.2, psi_dot=0.05))
        att.append(r["attitude"][0] - 0.2)
        force.append(r["specific_force"][2] - 9.80665 / math.cos(0.2))
        rates.append(r["rates"][2] - 0.05 * math.cos(0.2))
    assert std_ok(att, s.attitude_noise) and std_ok(force, s.inertial_accel_noise)
    # rate error = stationary drift + white noise
    assert std_ok(rates, math.hypot(s.inertial_drift_std, s.inertial_rate_noise))


def test_optical_flow_is_body_frame_ground_velocity_with_relative_noise():
    cfg = Config()
    f = OpticalFlow(cfg, np.random.default_rng(5), dropout=0.0)
    psi, vg = 0.7, np.array([80.0, 60.0])
    body = np.array([math.cos(psi) * vg[0] + math.sin(psi) * vg[1],
                     -math.sin(psi) * vg[0] + math.cos(psi) * vg[1]])
    out = []
    for i in range(N):
        out.append(f.read(truth(t=i * cfg.sensors.flow_interval, psi=psi, vg=vg)))
    out = np.array(out)
    sd = cfg.sensors.flow_rel_std * 100.0
    for j in range(2):
        assert mean_ok(out[:, j], body[j], sd) and std_ok(out[:, j], sd)


def test_optical_flow_dropout_rate_interval_and_bank_limit():
    cfg = Config()
    f = OpticalFlow(cfg, np.random.default_rng(6), dropout=0.2)
    got = [f.read(truth(t=i * cfg.sensors.flow_interval)) is not None for i in range(N)]
    assert abs(np.mean(got) - 0.8) < 4 * math.sqrt(0.16 / N)
    f2 = OpticalFlow(cfg, np.random.default_rng(7), dropout=0.0)
    assert f2.read(truth(t=0.0)) is not None and f2.read(truth(t=0.5)) is None
    assert f2.read(truth(t=10.0, phi=50 * DEG)) is None


def test_landmark_fix_noise_and_range_gate():
    cfg = Config()
    sc = fixture("calibrate_edge", cfg)
    lm = sc.zones.landmarks[0].position
    L = LandmarkFix(cfg, sc.zones, np.random.default_rng(8))
    p0 = lm + np.array([1200.0, -900.0])
    out = np.array([L.read(truth(t=i * cfg.sensors.landmark_interval, x=p0[0], y=p0[1]))["position"]
                    for i in range(N)])
    sd = cfg.sensors.landmark_std
    for j in range(2):
        assert mean_ok(out[:, j], p0[j], sd) and std_ok(out[:, j], sd)
    far = lm + np.array([2100.0, 0.0])
    assert L.read(truth(t=1e6, x=far[0], y=far[1])) is None


def test_camera_detection_and_false_alarm_rates():
    cfg = Config()
    cam = Camera(cfg, [[0.0, 0.0]], np.random.default_rng(9))
    s = cfg.sensors
    hit = [cam.read(truth(t=i * s.camera_look_interval, x=100.0, y=0.0))["detect"] for i in range(N)]
    fa = [cam.read(truth(t=(N + i) * s.camera_look_interval, x=5000.0, y=0.0))["detect"]
          for i in range(N)]
    assert abs(np.mean(hit) - s.camera_pd) < 4 * math.sqrt(s.camera_pd * (1 - s.camera_pd) / N)
    assert abs(np.mean(fa) - s.camera_pfa) < 4 * math.sqrt(s.camera_pfa * (1 - s.camera_pfa) / N)
    assert cam.read(truth(t=1e9), sweeping=False) is None


def test_traffic_sensor_noise_field_of_regard_and_range():
    cfg = Config()
    s = cfg.sensors
    ts = TrafficSensor(cfg, np.random.default_rng(10))
    psi = 0.3
    rel = 1.0                                       # 57 deg left of the nose
    r0 = 4000.0
    pos = (r0 * math.cos(psi + rel), r0 * math.sin(psi + rel), 0.0)
    rs, bs, es, n_det = [], [], [], 0
    for i in range(N):
        out = ts.read(truth(t=float(i), x=0.0, y=0.0, psi=psi, intruders=[(1, pos, (0, 0, 0))]))
        if out:
            n_det += 1
            rs.append(out[0]["range"])
            bs.append(wrap(out[0]["bearing"] - rel))
            es.append(out[0]["elevation"])
    pd = ts.pd(r0)
    assert abs(n_det / N - pd) < 4 * math.sqrt(pd * (1 - pd) / N)
    assert mean_ok(rs, r0, s.traffic_range_std) and std_ok(rs, s.traffic_range_std)
    assert mean_ok(bs, 0.0, s.traffic_bearing_std) and std_ok(bs, s.traffic_bearing_std)
    assert mean_ok(es, 0.0, s.traffic_elevation_std) and std_ok(es, s.traffic_elevation_std)
    behind = (-4000 * math.cos(psi), -4000 * math.sin(psi), 0.0)
    far = (11000 * math.cos(psi), 11000 * math.sin(psi), 0.0)
    assert ts.read(truth(t=1e6, x=0, y=0, psi=psi, intruders=[(1, behind, (0, 0, 0))])) == []
    assert ts.read(truth(t=2e6, x=0, y=0, psi=psi, intruders=[(1, far, (0, 0, 0))])) == []
