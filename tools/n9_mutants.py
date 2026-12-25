"""N9: each test can fail. One deliberate defect at a time, as in n8_mutants.py,
whose runner this uses. Run from python/, with no other test running there:

    python ../tools/n9_mutants.py                  # all mutants
    python ../tools/n9_mutants.py "gusts taken as independent"
"""
import sys

import n8_mutants

HAZ = "tests/test_n9_hazards.py"
MB, CON, SH, TR = "world/microburst.py", "reflex/conflict.py", "reflex/shear.py", "reflex/triggers.py"
CTL, FUN, HZ, APP, ENC = "reflex/controller.py", "reflex/funnels.py", "world/hazards.py", "sim/approach.py", "sim/reflex_flight.py"
T2 = "tests/test_n9_controller.py"
REG, TOUR, CMP, T3 = "reflex/regions.py", "sim/tour.py", "experiments/n9_compare.py", "tests/test_n9_links.py"
REC, SCN, RSL, T4 = "interface/replay_reflex.py", "experiments/n9_record.py", "experiments/n9_results.py", "tests/test_n9_replay.py"
PAGE = "tests/test_n6_page.py"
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
    "funnel spread dropped": (CON, 'z @ np.swapaxes(self.L[a], 1, 2)', '0 * z @ np.swapaxes(self.L[a], 1, 2)', HAZ, "spread"),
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
    # who flies
    "no hysteresis": (CTL, "p_after < self.cfg.reflex.release_ratio * min(", "p_after < min(", T2, "hysteresis"),
    "release while still detected": (CTL, "return not detected and p_after <", "return p_after <", T2, "either"),
    "detection re-engages at once": (CTL, "            detected = p > engage_level(self.cfg, self.theta) and self.agent != REACT\n", "            pass\n", T2, "either"),
    "old detections block new events": (CTL, 't - self.events[-1]["end"] < r.T_h', "True", T2, "either"),
    "detection-only reads the belief": (CTL, 'if self.agent == "full" else r.pi_0', 'if True else r.pi_0', T2, "agents_differ"),
    "threshold ignores the tactical level": (CTL, "return theta * math.exp((r.pi_tactical - r.pi_0) / r.kappa)", "return theta", T2, "threshold"),
    "hands back while traffic still comes": (CTL, "self.detected or self.approaching(own))", "self.detected)", T2, "holds_until"),
    "waits for traffic that will miss": (CTL, "< self.cfg.tactical.sep_horizontal:", "< 1e9:", T2, "holds_until"),
    "limit reached, hands back anyway": (CTL, "sw.change(t, names[int(np.argmin(np.round(self.risks(t, own, names), 9)))])", "sw.release(t)", T2, "holds_until"),
    "climbs until the stall": (CTL, 'spent = own["V"] < self.slowest and sw.flying in CLIMBS', "spent = False", T2, "level_off"),
    "climbs offered at any speed": (CTL, 'if n not in CLIMBS or own["V"] > self.slowest)', "if n)", T2, "level_off"),
    "speed never won back": (ENC, "max(self.V, self.cfg.airframe.v_cruise)", "self.V", T2, "keeps_the_stall"),
    "no habit on going on": (CTL, "self.G = self.price * P - habit", "self.G = self.price * P + habit", T2, "nothing_beats"),
    "maneuver chosen from the worst": (CTL, "names[int(np.argmin(np.round(self.G, 9)))]", "names[int(np.argmax(np.round(self.G, 9)))]", T2, "clears"),
    "present turn counted as fixed": (CTL, "min(self.p, self.risk_of_holding(t, own))", "max(self.p, self.risk_of_holding(t, own))", T2, "simply_stop"),
    # the look-up
    "funnels assume level flight": (FUN, "_corner(self.climbs, climb)]", "_corner(self.climbs, 0.0)]", T2, "state_it_starts"),
    "left bank not mirrored": (FUN, "[..., MIRROR, :, :] * flip,", "[..., MIRROR, :, :],", T2, "state_it_starts"),
    "breaks not swapped in the mirror": (FUN, 'for n in REPERTOIRE]', 'for n in REPERTOIRE] and list(range(6))', T2, "state_it_starts"),
    # events and flights
    "entry time off by a second": (HZ, "k0 = k - round((onset + LEAD_IN) / dt)", "k0 = k - round((onset + LEAD_IN + 1.0) / dt)", T2, "labelled"),
    "passing traffic may enter": (HZ, "if d[k] < 1.05 or d[k] > 3.0:", "if d[k] > 3.0:", T2, "labelled"),
    "traffic seen before pick-up": (ENC, "if t + 1e-9 >= event.seen_from else []", "if True else []", T2, "comes_back"),
    "tactical level still commands": (ENC, "if k % slow == 0 and man is None:", "if k % slow == 0:", T2, "comes_back"),
    # the approach
    "energy residual without thrust and drag": (APP, " - self.Va * push / (self.aux[\"mass\"] * G0)", "", T2, "residuals"),
    "table read at the wrong distance": (CTL, "        d = s - self.centre\n", "        d = s - self.centre + 600.0\n", T2, "table_matches"),
    "escape and going on swapped": (CTL, "        return np.where(d > self.starts[-1], np.inf, out)", "        return np.where(d > self.starts[-1], np.inf, out[::-1])", T2, "table_matches"),
    # the links
    "threshold moves the wrong way": (REG, "logit(base) - logit(self.share(region))", "logit(base) + logit(self.share(region))", T3, "bayes or low_where"),
    "cut arm still adapts": (REG, "        if not self.link:\n            return base\n", "", T3, "cut_arm"),
    "passing traffic not reported": (REG, 'self.b[region] += 1.0 - report["hazard"]', "pass", T3, "low_where"),
    "level left unbounded": (REG, "r.level_range[0]), r.level_range[1])", "0.0), 1.0)", T3, "low_where"),
    "report reads the truth": (REG, 'hazard=float(min(out["peak_p"], 1.0))', 'hazard=float(out["hazard"])', T3, "own_view"),
    "reused though P passed the level": (TOUR, 'flight["peak_p"] <= level', "True", T3, "below_its_peak"),
    "regions swapped": (TOUR, "r.tour_shares[g]", "r.tour_shares[1 - g]", T3, "shares"),
    # scoring
    "onsets counted as separate evidence": (CMP, "return np.array([np.mean(d[s]) for s in sorted(d)])", "return np.concatenate([d[s] for s in sorted(d)])", T3, "count_as_one"),
    "curve starts at zero": (CMP, "sorted([(0.0, 1.0 - none.mean())]", "sorted([(0.0, 0.0)]", T3, "curve_starts"),
    "curves compared past their reach": (CMP, "top = min(a[0].max(), b[0].max())", "top = 1.0", T3, "both_reach"),
    "signs of the ROC gap flipped": (CMP, "d = at(*a, grid) - at(*b, grid)", "d = at(*b, grid) - at(*a, grid)", T3, "find_what"),
    "touching the margin passes": (CMP, "not_worse=bool(lo > -MARGIN)", "not_worse=True", T3, "other_way"),
    "link metrics swapped": (CMP, "f(t[\"cut\"]) - f(t[\"link\"])", "f(t[\"link\"]) - f(t[\"cut\"])", T3, "find_what"),
    "reactive agent keeps the veto": (CTL, "self.p if sw.agent != REACT else np.inf", "self.p", T2, "no_veto"),
    "ROC scored against the vetoed baseline": (CMP, 'def score_roc(R, base="react"', 'def score_roc(R, base="detect"', T3, "right_baseline"),
    "one sample is a loss": (TR, "[-round(self.cfg.sensors.air_rate):]", "[-1:]", HAZ, "sustained"),
    # the replay's reflex stream, scene 6 and the page
    "recorder moves the belief": (REC, "        on, escape = rx.risks(s)\n", "        on, escape = rx.risks(s)\n        rx.belief.update(s, 100.0, 0.0, 0.0)\n", T4, "does_not_change"),
    "log keeps P(cell) as P(hazard)": (REC, "rx.switch.pi, rx.p, rx.belief.p_cell()", "rx.switch.pi, rx.belief.p_cell(), rx.belief.p_cell()", T4, "streams_match"),
    "risks logged swapped": (REC, "on, escape = rx.risks(s)", "escape, on = rx.risks(s)", T4, "choice_logged"),
    "belief bars off by one": (REC, "(rx.belief.centre // BIN).astype(int)", "(rx.belief.centre // BIN).astype(int) // 2", T4, "belief_drawn"),
    "wind arrows upside down": (REC, "_r(w[i, j, 2], 2)]", "_r(-w[i, j, 2], 2)]", T4, "arrows"),
    "maneuvers not checked against the log": (REC, "    if flown != inside:", "    if False:", T4, "refused"),
    "margin moment finds the slowest instant": (SCN, 'return who, next((t for t, v in zip(tr["t"], tr["ratio"]) if v < margin), None)',
        'return who, tr["t"][tr["ratio"].index(min(tr["ratio"]))]', T4, "as_written"),
    "page's two baselines swapped": (RSL, '("h1", "H9.1"), ("h3", "H9.3")', '("h1", "H9.7"), ("h3", "H9.3")', T4, "results_match"),
    "prevented and caused swapped": (RSL, '"prevented": int(sum(o["none"]["breach"] and not o[a]["breach"]', '"prevented": int(sum(o[a]["breach"] and not o["none"]["breach"]', T4, "results_match"),
    "half the onset test is enough": (RSL, 'S["H9.1"]["verdict"] == S["H9.2"]["verdict"] == "supported"', 'S["H9.2"]["verdict"] == "supported"', T4, "not_passed"),
    "reflex result typed in": ("../web/scenes.js", "{{n9.hypotheses.h1.mean|f1}} points", "2.7 points", PAGE, "results"),
    "view reads one look late": ("../web/approach.js", "const now = (a, t) => at(LOG(a).t, t)", "const now = (a, t) => at(LOG(a).t, t - 1)", PAGE, "traces and scene6"),
    "a button lands beside its moment": ("../web/flight.js", "seek(+b.dataset.t);", "seek(+b.dataset.t - .3);", PAGE, "lands and scene6"),
}

if __name__ == "__main__":
    sys.exit(1 if n8_mutants.main(sys.argv[1:]) else 0)
