"""N9: each test can fail. One deliberate defect at a time, as in n8_mutants.py,
whose runner this uses. Run from python/, with no other test running there:

    python ../tools/n9_mutants.py                  # all mutants
    python ../tools/n9_mutants.py "gusts taken as independent"
"""
import sys

import n8_mutants

HAZ = "tests/test_n9_hazards.py"
MB, CON, SH, TR = "world/microburst.py", "reflex/conflict.py", "reflex/shear.py", "reflex/triggers.py"
n8_mutants.MUTANTS = {
    # the downburst
    "sink ignores the surface layer": (MB, "+ self.eps * np.expm1(-z / self.eps))", ")", HAZ, "cell"),
    "surface layer as before N9": (MB, "m.outflow_depth / m.depth_ratio)", "30.0)", HAZ, "paper"),
    "updraft adds to F": (MB, "/ G0 - cell.wind(p)[..., 2] / V", "/ G0 + cell.wind(p)[..., 2] / V", HAZ, "f_factor"),
    # the conflict belief
    "intents all equally likely": (CON, "np.repeat(track.mu / n, n)", "np.full(4 * n, 0.25 / n)", HAZ, "slow_count"),
    "intruders never change intent": (CON, "mode = np.minimum((self.switch[k][:, None] > self.Pi[mode]).sum(1), 3)",
        "pass", HAZ, "slow_count or come_true"),
    "only the end of the horizon counts": (CON, ".any(axis=1)", "[:, -1]", HAZ, "slow_count"),
    "height ignored": (CON, " & (np.abs(rel[..., 2]) < b)", "", HAZ, "slow_count or sits_inside"),
    "chances of two intruders added": (CON, "clear *= 1.0 - hit @ f.weight", "clear -= hit @ f.weight", HAZ, "either_one"),
    "fresh draws at every return": (CON, """            if i not in self.futures:
                self.futures[i] = Futures(self.cfg, self.steps,
                                          np.random.default_rng([self.seed, 9101, i]))""",
        "            self.futures[i] = Futures(self.cfg, self.steps, np.random.default_rng())", HAZ, "same_futures"),
    "tracker's uncertainty dropped": (CON, 'np.einsum("jab,jnb->jna", L, self.start)', "0.0 * self.start", HAZ, "come_true or slow_count"),
    "left and right swapped": (CON, "m[..., 0], -m[..., 1], m[..., 2]", "m[..., 0], m[..., 1], m[..., 2]", HAZ, "aircraft_goes"),
    "funnel spread dropped": (CON, 'self._at(self.L[pick], tau), z)', 'self._at(self.L[pick], tau), 0 * z)', HAZ, "spread"),
    "continue flies straight out of a turn": (CON, "(turn or climb):", "climb > 99:", HAZ, "keeps_the_turn"),
    # the shear belief
    "gusts taken as independent": (SH, "self.A[1:, 1:] = Ad", "self.A[1:, 1:] = 0 * Ad", HAZ, "exact"),
    "constant assumed known": (SH, "self.P[0, 0] = 20.0 ** 2", "self.P[0, 0] = 1e-6", HAZ, "exact"),
    "updraft residual unused": (SH, "            + self.channels[1].step(updraft - np.r_[0.0, w])",
        "            + 0 * self.channels[1].step(updraft - np.r_[0.0, w])", HAZ, "exact"),
    "tailwind sign flipped": (SH, "self.channels[0].step(tailwind - np.r_[0.0, W])", "self.channels[0].step(tailwind + np.r_[0.0, W])", HAZ, "exact"),
    "surprise leaves the evidence out": (SH, "        self.ln_q = a - ev\n        return -float(ev)",
        "        self.ln_q = a - ev\n        return -float(ll.max())", HAZ, "exact or equals_surprise"),
    "hazard averaged over 300 m": (SH, "k = round(mb.f_length / step)", "k = round(300.0 / step)", HAZ, "stretch"),
    "hazard looks at one instant": (SH, "ahead = s + self.V * (self.cfg.reflex.T_h if T_h is None else T_h)", "ahead = s",
        HAZ, "stretch"),
    # the detected triggers
    "closing not required": (TR, 'hit |= a["range"] < b["range"]', "hit |= True", HAZ, "detected_traffic"),
    "return paired with any other": (TR, "min(self.before, key=lambda b: self._gap(a, b))", 'max(self.before, key=lambda b: b["range"])',
        HAZ, "apart"),
    "one sample is a loss": (TR, "[-round(self.cfg.sensors.air_rate):]", "[-1:]", HAZ, "sustained"),
}

if __name__ == "__main__":
    sys.exit(1 if n8_mutants.main(sys.argv[1:]) else 0)
