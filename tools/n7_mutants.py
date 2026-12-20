"""N7: each acceptance test can fail. Applies one deliberate defect at a
time to the N7 code, runs the tests that should catch it, restores the file,
and prints CAUGHT or NOT CAUGHT. Run from python/:

    python ../tools/n7_mutants.py                  # all mutants (about 1 min)
    python ../tools/n7_mutants.py "euler integrator"

Every mutant was CAUGHT on Dec 20 2026 (milestone_notes.md, N7). Two were
not on the first pass (the Jxz moment term and the stall-margin cap); the
tests were strengthened, not the mutants weakened.
"""
import sys, subprocess, textwrap, os
MUT0 = {
 "3-DOF bank sign not flipped": ("aircraft/autopilot.py",
   '    return {"phi": -np.asarray(phi_c, dtype=float), "V": V_c, "h": h}',
   '    return {"phi": np.asarray(phi_c, dtype=float), "V": V_c, "h": h}',
   "same_track"),
 "bm_drag (ruling an off)": ("aircraft/dynamics6dof.py",
   "            CD = self.cdp + self.k_ind * ((1 - sig) * CL ** 2 + sig * CL_lin ** 2)",
   "            CD = self.cdp + self.k_ind * (ae.C_L_0 + ae.C_L_alpha * alpha) ** 2 + ae.C_D_delta_e * de",
   "turn_matches or fuel_flow_equals"),
 "euler integrator": ("aircraft/dynamics6dof.py",
   "        xn = x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)",
   "        xn = x + dt * k1",
   "energy or fourth_order"),
 "Jxz coupling dropped in rdot": ("aircraft/dynamics6dof.py",
   'dx[:, 12] = G["g7"] * p * q - G["g1"] * q * r + G["g4"] * L + G["g8"] * N',
   'dx[:, 12] = G["g7"] * p * q - G["g1"] * q * r + G["g8"] * N',
   "torque_free or inverse_inertia"),
 "q r coupling dropped in rdot": ("aircraft/dynamics6dof.py",
   'dx[:, 12] = G["g7"] * p * q - G["g1"] * q * r + G["g4"] * L + G["g8"] * N',
   'dx[:, 12] = G["g7"] * p * q + G["g4"] * L + G["g8"] * N',
   "torque_free"),
 "eta counted twice (sec 3.4 as written)": ("aircraft/dynamics6dof.py",
   "        T = thr * P_th / Vs",
   "        T = thr * P_th * self.eta / Vs",
   "thrust_power or trim_exists or turn_matches"),
 "no rate-limit logging": ("aircraft/dynamics6dof.py",
   "            rate = np.abs(raw) > self.act_rate * (1 + 1e-9)",
   "            rate = np.zeros_like(raw, dtype=bool)",
   "saturat"),
 "no sideslip hold": ("aircraft/autopilot.py",
   "        dr = sched * (-sd.beta_kp * beta - sd.beta_ki * self.i_beta",
   "        dr = 0.0 * sched * (-sd.beta_kp * beta - sd.beta_ki * self.i_beta",
   "steady_turns_are_steady or turn_matches"),
 "no stall-margin cap on n_c": ("aircraft/autopilot.py",
   "        n_c = np.clip(n_c, 0.0, n_allow)",
   "        n_c = np.clip(n_c, 0.0, self.cfg.limits.load_factor_max)",
   "mtow and not funnel"),
 "elevator limit 3 deg": ("config.py",
   '    elevator_max: float = _p(25 * DEG, "rad", assumed=(20 * DEG, 30 * DEG))',
   '    elevator_max: float = _p(3 * DEG, "rad", assumed=(2 * DEG, 30 * DEG))',
   "trim_exists"),
 "conformal radius from fit runs": ("aircraft/maneuvers.py",
   "    dc = np.sort(f.distances(cal))",
   "    dc = np.sort(f.distances(fit))[: len(cal)]",
   "funnel_contains"),
}
MUT = {k: v for k, v in MUT0.items() if k in sys.argv[1:]} or MUT0
for name, (path, old, new, k) in MUT.items():
    src = open(path).read()
    assert src.count(old) == 1, (name, src.count(old))
    open(path, "w").write(src.replace(old, new))
    try:
        r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x", "tests/test_n7_dynamics.py",
                            "tests/test_n7_funnels.py", "-k", k, "-p", "no:cacheprovider"],
                           capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS="1"))
        last = r.stdout.strip().splitlines()[-1]
        print(f"{name:42s} -> {'CAUGHT' if r.returncode else 'NOT CAUGHT'}: {last}")
    finally:
        open(path, "w").write(src)
