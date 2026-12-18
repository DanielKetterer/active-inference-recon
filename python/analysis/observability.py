"""R1 check of the navigation model's observability (mathematical_model.md
sec. 4.3). This is the model the N2 filter will implement; N2 reruns these
checks against the filter itself.

State s = [x, y, w_x, w_y, b, k].
    psi_meas = psi + b          V_meas = (1 + k) V
Dead reckoning (the filter's motion model):
    psi_hat = psi_meas - b      V_hat = V_meas / (1 + k)
    d/dt [x, y] = V_hat [cos psi_hat, sin psi_hat] + [w_x, w_y]

Measurements:
    gps_pos   [x, y]                              world frame
    gps_vel   d/dt [x, y]                         world frame
    landmark  [x, y]                              world frame
    flow      R(-psi) d/dt [x, y]                 body frame (true heading)

The filter evaluates flow at psi_hat, the only heading it has.
"""

import numpy as np

N = 6
NAMES = ("x", "y", "w_x", "w_y", "b", "k")


def _rot(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def ground_velocity(s, psi_meas, v_meas):
    psi = psi_meas - s[4]
    v = v_meas / (1.0 + s[5])
    return v * np.array([np.cos(psi), np.sin(psi)]) + s[2:4]


def h_flow(s, psi_meas, v_meas):
    return _rot(-(psi_meas - s[4])) @ ground_velocity(s, psi_meas, v_meas)


def h_gps_vel(s, psi_meas, v_meas):
    return ground_velocity(s, psi_meas, v_meas)


def h_pos(s, psi_meas=None, v_meas=None):
    return s[:2].copy()


def jacobian(fun, s, *args, eps=1e-6):
    cols = []
    for i in range(len(s)):
        d = np.zeros(len(s))
        d[i] = eps
        cols.append((fun(s + d, *args) - fun(s - d, *args)) / (2 * eps))
    return np.column_stack(cols)


def headings(path, n):
    if path == "straight":
        return np.zeros(n)
    if path == "orbit":
        return np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    raise ValueError(path)


def observability_matrix(sensor, s, path="orbit", v_meas=103.0, dt=2.0, n=60):
    """Stack H_t Phi_{t,0} along a trajectory. For the static sensors (flow,
    gps_vel) the position rows play no part, so Phi only matters for
    position fixes."""
    fun = {"flow": h_flow, "gps_vel": h_gps_vel, "pos": h_pos}[sensor]
    phi = np.eye(N)
    rows = []
    st = s.copy()
    for psi in headings(path, n):
        rows.append(jacobian(fun, st, psi, v_meas) @ phi)
        # Phi_{t+1} = (I + dt * df/ds) Phi_t, f = [ground velocity, 0, 0, 0, 0]
        def f(z, p=psi):
            out = np.zeros(N)
            out[:2] = ground_velocity(z, p, v_meas)
            return out
        A = np.eye(N) + dt * jacobian(f, st)
        phi = A @ phi
        st = st + dt * f(st)
    return np.vstack(rows)


def rank(O, rtol=1e-8):
    sv = np.linalg.svd(O, compute_uv=False)
    return int(np.sum(sv > rtol * sv[0])), sv


def null_directions(O, rtol=1e-8):
    _, sv, vt = np.linalg.svd(O)
    r = int(np.sum(sv > rtol * sv[0]))
    return vt[r:]


def rotation_direction(s):
    """The direction that flow can never see: raise the heading bias by db and
    rotate the wind estimate by -db. Flow is [V_hat, 0] + R(b - psi_meas) w,
    which depends on b and w only through R(b) w."""
    d = np.zeros(N)
    d[2], d[3] = s[3], -s[2]
    d[4] = 1.0
    return d / np.linalg.norm(d)


if __name__ == "__main__":
    for wind in (0.0, 15.0):
        s = np.array([0.0, 0.0, wind, 0.0, np.radians(2.0), 0.03])
        for sensor in ("flow", "gps_vel", "pos"):
            for path in ("straight", "orbit"):
                O = observability_matrix(sensor, s, path)
                cols = slice(2, 6) if sensor != "pos" else slice(0, 6)
                r, _ = rank(O[:, cols])
                print(f"wind {wind:4.1f}  {sensor:8s} {path:8s}  rank {r} of "
                      f"{cols.stop - cols.start}")
