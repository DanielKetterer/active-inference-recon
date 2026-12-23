"""N8: each test can fail. Applies one deliberate defect at a time to the N8
code, runs the tests that should catch it, restores the file, and prints
CAUGHT or NOT CAUGHT. Run from python/:

    python ../tools/n8_mutants.py                  # all mutants (a few minutes)
    python ../tools/n8_mutants.py "stake ignored in plans"
"""
import os
import signal
import subprocess
import sys

# killed by a time limit, still restore the file: run the `finally` below
signal.signal(signal.SIGTERM, lambda *a: sys.exit(143))

COSTS = "tests/test_n8_costs.py"
IMM = "tests/test_n8_imm.py"
TRAFFIC = "tests/test_n8_traffic.py"
TACTICAL = "tests/test_n8_tactical.py"
LINK = "tests/test_n8_link.py"
SCORE = "tests/test_n8_compare.py"
RESERVE, RETURNS = "tests/test_n8_reserve.py", "tests/test_n8_return.py"
REPLAY, PAGE = "tests/test_n8_replay.py", "tests/test_n6_page.py"
REC, SCN, VIEW = "interface/replay_traffic.py", "experiments/n8_record.py", "../web/traffic.js"
MUTANTS = {
    # Return's run-out (ruling co)
    "run-out back at 2 radii": ("config.py", 'return_runout: float = _p(2.5,', 'return_runout: float = _p(2.0,', RETURNS, "circle"),
    "every fly-to-point runs out farther": ("mission/guidance.py", "(cfg.mission.return_runout if kind == RETURN else 2.0)",
        "cfg.mission.return_runout", RETURNS, "only_return"),
    "planner expects the old run-out": ("mission/guidance.py", "m.covariance_max_turn, run_out(cfg, kind), goto_radius(cfg)]",
        "m.covariance_max_turn, 2.0 * goto_radius(cfg), goto_radius(cfg)]", RETURNS, "only_return"),
    # the fuel reserve (ruling cn)
    "no charge for the reserve used": ("mission/planner.py", "c_short * last.fuel_eval + c_used * last.used\n",
        "c_short * last.fuel_eval\n", RESERVE, "deeper"),
    "best-guess agent left out of the fix": ("mission/planner.py", "c_short * last.fuel_eval_ce + c_used * last.used_ce",
        "c_short * last.fuel_eval_ce", RESERVE, "gets_home and ce"),
    "reserve used not capped at all of it": ("mission/planner.py", "(above(0.0) - above(reserve)) / reserve, 0.0), 1.0)",
        "above(0.0) / reserve, 0.0), 9.0)", RESERVE, "simulation"),
    "scored runs follow the new planner": ("config.py", """    cfg = Config()
    cfg.mission.cost_reserve_used = 0.0
    return cfg""", """    cfg = Config()
    return cfg""", RESERVE, "recorded"),
    # the results the page shows
    "page's best guess and no-information swapped": ("experiments/n8_results.py", '"h2": "H8.2", "h3": "H8.3"', '"h2": "H8.3", "h3": "H8.2"',
        "tests/test_n8_results.py", "match"),
    "touching zero counted as a win": ("experiments/n8_compare.py", "    if lo > 0:\n        return dict(out, verdict=\"supported\"",
        "    if lo >= 0:\n        return dict(out, verdict=\"supported\"", "tests/test_n8_results.py", "scores_are"),
    "traffic result typed in": ("../web/scenes.js", "{{n8.hypotheses.h3.deviation.mean|f0}} m more", "449 m more",
        "tests/test_n6_page.py", "results"),
    # the replay's tactical stream and the page's scene 5
    "recorder moves the agent's tracks": (REC, "        if self.k % self.per == 0:\n",
        "        agent.tracks.predict(t + 0.5)\n        if self.k % self.per == 0:\n", REPLAY, "does_not_change"),
    "decisions logged one late": (REC, "        if t + 1e-9 >= due:", "        if t + 1e-9 >= due + 0.5:", REPLAY, "every_decision"),
    "information left out of the logged terms": (REC, 'TERMS = ("loss", "deviation", "fuel", "information")',
        'TERMS = ("loss", "deviation", "fuel")', REPLAY, "every_decision"),
    "no-information pick keeps the information": (REC, 'information=np.zeros(len(full["G"]))', 'information=full["terms"]["information"]',
        REPLAY, "every_decision"),
    "rule's pick asked from the wrong side": (REC, '{"action": int(rule_based(s, ref, live, self.cfg, turning)[0])}',
        '{"action": int(rule_based(s, ref, live, self.cfg, 1)[0])}', REPLAY, "picks_are"),
    "fan labels left as right": (REC, 'INTENTS = ("straight", "left", "right", "vertical")',
        'INTENTS = ("straight", "right", "left", "vertical")', REPLAY, "fan_shows"),
    "in view judged from the start heading": (REC, "in_view(cfg, v[0], v[1], v[2], r[1].psi)", "in_view(cfg, v[0], v[1], v[2], 0.0)",
        REPLAY, "follows_the_nose"),
    "sure at half": (SCN, "if mu and max(mu[0]) >= RESOLVED", "if mu and max(mu[0]) >= 0.5", REPLAY, "scored_flight or moment"),
    "reader accepts a track without its intent": (REC, 'if any(len(a) != len(b) for a, b in zip(tac["tracks"], tac["intent"])):',
        "if False:", REPLAY, "refuses"),
    "traffic view one sweep behind": (VIEW, "const sweep = (a, t) => at(TAC(a).t, t)", "const sweep = (a, t) => Math.max(at(TAC(a).t, t) - 1, 0)",
        PAGE, "traces and scene5"),
    "traffic panel never updates": (VIEW, "if (key === panelKey) return;", "if (panelKey) return;", PAGE, "traces and scene5"),
    "ring size typed in": (VIEW, "inside ${num(m + '.sep_horizontal', 'km')} km", "inside 2 km", PAGE, "traces and scene5"),
    "text credits the learning term": ("../web/scenes.js", "['scene.report.held.no_info', 10]", "['scene.report.held.no_info', 0]",
        PAGE, "lands and scene5"),
    "traffic view too wide for a phone": ("../web/lab.css", " .picks.four{grid-template-columns:1fr 1fr}", " .picks.four{grid-template-columns:repeat(4,160px)}",
        PAGE, "phone"),
    # the scoring of H8.6 (ruling cm)
    "link losses scored the wrong way round": ("experiments/n8_compare.py",
        'diff("mission", "cut", "link", "lost", ms)', 'diff("mission", "link", "cut", "lost", ms)',
        SCORE, "targets_and_losses"),
    "two link metrics, each at the full error rate": ("experiments/n8_compare.py",
        "LINK_LEVEL = 0.975", "LINK_LEVEL = 0.95", SCORE, "share_the_error"),
    # the shared cost table (rulings be, bm)
    "aircraft left out of the price": ("config.py",
        '"threat_per_min": hz.threat_loss_per_min * (hz.aircraft_value + stake)',
        '"threat_per_min": hz.threat_loss_per_min * stake', COSTS, "scaled_prices or loss_chance"),
    "separation loss not scaled by the stake": ("config.py",
        '"loss_of_separation": hz.los_weight * (hz.aircraft_value + stake)',
        '"loss_of_separation": hz.los_weight * hz.aircraft_value', COSTS, "loss_chance"),
    "flat switch ignored": ("config.py",
        '    if hz.pricing == "flat":', '    if hz.pricing == "off":', COSTS,
        "unknown or loss_chance or flat_prices"),
    "stake ignored in plans": ("mission/planner.py",
        'hazard_price(self.cfg, "threat_per_min", rates[k].get("stake", 0.0))',
        'hazard_price(self.cfg, "threat_per_min", 0.0)', COSTS, "own_stake"),
    "every agent priced at the full agent's stake": ("mission/planner.py",
        'hazard_price(self.cfg, "threat_per_min", rates[k].get("stake", 0.0))',
        'hazard_price(self.cfg, "threat_per_min", rates["full"].get("stake", 0.0))',
        COSTS, "own_stake"),
    "cells past the horizon keep the S = 0 price": ("mission/planner.py",
        'values = {k: self._reprice(values[k], rates[k]["stake"]) for k in MODES}',
        'values = dict(values)', COSTS, "cells_and_plans"),
    "shadow price from cells at the S = 0 price": ("mission/planner.py",
        'self._reprice(values[k], stake).ravel()', 'values[k].ravel()', COSTS,
        "cells_and_plans"),
    "replay prices the mean exposure at CE's stake": ("interface/replay.py",
        'T["ce"]["c_threat"] * (own / ce)', 'T["ce"]["c_threat"]', COSTS, "replay"),
    # the tracker (ruling bv and the tests beside it)
    "filters not mixed": ("estimation/traffic_imm.py",
        "m0 = w.T @ self.m", "m0 = self.m.copy()", IMM, "mixing"),
    "spread of the merged means dropped": ("estimation/traffic_imm.py",
        ' + np.einsum("ij,ija,ijb->jab", w, d, d)', "", IMM, "mixing"),
    "intent switching ignored": ("estimation/traffic_imm.py",
        "self.mu, self.t = cbar, self.t + dt", "self.mu, self.t = self.mu, self.t + dt",
        IMM, "missed or mixing"),
    "left and right swapped": ("estimation/traffic_imm.py",
        "(0.0, tr.turn_rate, -tr.turn_rate, 0.0)", "(0.0, -tr.turn_rate, tr.turn_rate, 0.0)",
        IMM, "recognised"),
    "elevation ignored": ("estimation/traffic_imm.py",
        'ret["range"], own_psi + ret["bearing"], ret["elevation"]',
        'ret["range"], own_psi + ret["bearing"], 0.0', IMM, "conversion"),
    "association takes the first return, not the nearest": ("estimation/traffic_imm.py",
        "pairs = sorted((d, i, k)", "pairs = sorted((0 * d, i, k)", IMM, "association"),
    # simulated traffic and the encounter set (proposed bx, by)
    "no minimum dwell": ("world/traffic.py",
        "self.left = lo + self.rng", "self.left = 0 * lo + self.rng", TRAFFIC, "dwell"),
    "a turn flown the wrong way": ("world/traffic.py",
        "w = {LEFT: 1, RIGHT: -1}.get(self.intent, 0)", "w = {LEFT: -1, RIGHT: 1}.get(self.intent, 0)",
        TRAFFIC, "flies_the_intent"),
    "encounters where the intent does not matter": ("world/traffic.py",
        "ok &= (share >= e.loss_share[0]) & (share <= e.loss_share[1])", "ok &= share >= 0",
        TRAFFIC, "hangs"),
    "losses before a choice can be made": ("world/traffic.py",
        "ok = seen & ~lost[:, :, t < e.first_loss_min].any((1, 2))", "ok = seen", TRAFFIC, "hangs"),
    "forced label turns toward the intruder": ("world/traffic.py",
        "w = -np.where(pos[:, 1] >= 0, 1.0, -1.0)", "w = np.where(pos[:, 1] >= 0, 1.0, -1.0)",
        TRAFFIC, "forced"),
    "busy regions no busier": ("world/traffic.py",
        "(e.rate_busy if self.busy[region] else e.rate_quiet)", "e.rate_quiet", TRAFFIC, "regions_rate"),
    "no cap on live intruders": ("world/traffic.py",
        " and len(self.live) < self.cfg.scenario.intruders[1]", "", TRAFFIC, "regions_rate"),
    "only the first intruder can cause a loss": ("sim/encounter.py",
        "lost |= bool(separation_lost(cfg, rel))",
        "lost |= bool(separation_lost(cfg, rel)) and a is intruders[0]", TRAFFIC, "any_intruder"),
    "companions copy the first intruder": ("world/traffic.py",
        'encounter([seed, 4, k], cfg, forced="any") for k', "encounter(seed, cfg) for k",
        TRAFFIC, "companions"),
    "elevation measured from the wrong height": ("sensors/traffic.py",
        "pos[2] - truth.h", "pos[2]", TRAFFIC, "honest"),
    "tracks never dropped": ("estimation/traffic_imm.py",
        "if t - self.last[i] > self.cfg.traffic.drop_after", "if False", TRAFFIC, "carried"),
    "heading doubt ignored": ("estimation/traffic_imm.py",
        "math.hypot(s.traffic_bearing_std, psi_std)", "s.traffic_bearing_std", TRAFFIC, "heading"),
    # the tactical planner, agents and runner
    "field of regard ignored by the information term": ("tactical/planner.py",
        "& (off <= s.traffic_half_fov)", "& (off <= 4.0)", TACTICAL, "exactly_zero"),
    "return noise ten times too small": ("tactical/planner.py",
        "* (np.eye(3) - uu)) / looks[:, None, None]", "* (np.eye(3) - uu)) / (100 * looks[:, None, None])",
        TACTICAL, "tracker_would_learn"),
    "one look at the end of each stretch": ("tactical/planner.py",
        "tau = np.where(half.any(1), long - 1 - np.argmax(half[:, ::-1], 1), np.argmax(share, 1))",
        "tau = np.full(len(tr), long - 1)", TACTICAL, "tracker_would_learn"),
    "futures never switch intent": ("tactical/planner.py",
        "            if not likeliest_only:\n                mode", "            if False:\n                mode",
        TACTICAL, "predicted_spread"),
    "every agent plans on the likeliest intent": ("tactical/planner.py",
        'self.futures(f, agent == "mli")', "self.futures(f, True)", TACTICAL, "blind_to"),
    "loss needs only one of the two minima": ("tactical/planner.py",
        "< tc.sep_horizontal ** 2) & (np.abs", "< tc.sep_horizontal ** 2) | (np.abs", TACTICAL, "by_counting"),
    "saving fuel counts as a reason to leave the path": ("tactical/planner.py",
        "np.maximum(fuel - base, 0.0)", "(fuel - base)", TACTICAL, "nothing_to_avoid"),
    "stake left out of the tactical price": ("tactical/planner.py",
        'hazard_price(cfg, "loss_of_separation", stake)', 'hazard_price(cfg, "loss_of_separation")',
        TACTICAL, "differ_only"),
    "climbs stack": ("tactical/planner.py",
        "h = ref.h + tc.climb_step", "h = s.h + tc.climb_step", TACTICAL, "ladder"),
    "rule turns toward the intruder": ("tactical/planner.py",
        "side = turning or (-1 if near[1] >= 0 else 1)", "side = turning or (1 if near[1] >= 0 else -1)",
        TACTICAL, "rule_turns"),
    "sensor sees behind the aircraft": ("sensors/traffic.py",
        "abs(brg) > self.s.traffic_half_fov", "abs(brg) > 4.0", TACTICAL, "unseen"),
    # the link between the mission and tactical levels
    "encounters not reported": ("tactical/link.py",
        "                    self.belief.met(own.x, own.y)", "                    pass", LINK, "cut_arm"),
    "cut arm still learns": ("tactical/link.py",
        "        if self.link:\n            self.belief.paid", "        if True:\n            self.belief.paid", LINK, "cut_arm"),
    "deviation billed at the wrong scale": ("tactical/link.py",
        "(cross / tc.path_allowance) ** 2", "(cross / tc.height_allowance) ** 2", LINK, "report"),
    "one loss averaged into every bill": ("tactical/link.py",
        "self.dodge += dodge\n        self.losses += inside", "self.dodge += dodge + 35 * inside",
        LINK, "worthless"),
    "exposure not counted": ("tactical/link.py",
        "self.b[self.region(x, y)] += dt", "pass", LINK, "bill or learning"),
    "every refound intruder is new": ("tactical/link.py",
        "count = count if t - last <= tc.encounter_gap else 0", "count = 0", LINK, "lost_and_found"),
    "charge ignores the region": ("mission/planner.py",
        "self.traffic.charge_rate()[self.traffic.region(Bk[:, :, 6], Bk[:, :, 7])]",
        "self.traffic.charge_rate()[0]", LINK, "charged_for"),
    "allowance never tightens": ("tactical/link.py",
        "share = spare /", "share = 9.0 + spare /", LINK, "allowance"),
    "wind kept from the planner": ("tactical/planner.py",
        "tree = Tree(self.g, s0, ref, wind)", "tree = Tree(self.g, s0, ref)", LINK, "wind"),
}


def main(names):
    missed = 0
    for name, (path, old, new, tests, k) in MUTANTS.items():
        if names and name not in names:
            continue
        with open(path, encoding="utf8", newline="") as fh:
            src = fh.read()
        assert src.count(old) == 1, (name, src.count(old))
        try:
            with open(path, "w", encoding="utf8", newline="") as fh:
                fh.write(src.replace(old, new))
            r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x", tests, "-k", k,
                                "-p", "no:cacheprovider"], capture_output=True, text=True,
                               env=dict(os.environ, OMP_NUM_THREADS="1"))
        finally:
            with open(path, "w", encoding="utf8", newline="") as fh:
                fh.write(src)
        # 1 is "tests ran and failed"; anything else (no tests, import error) is not a catch
        missed += r.returncode != 1
        print(f"{name:48s} -> {'CAUGHT' if r.returncode == 1 else 'NOT CAUGHT'}: "
              f"{r.stdout.strip().splitlines()[-1]}", flush=True)
    return missed


if __name__ == "__main__":
    sys.exit(1 if main(sys.argv[1:]) else 0)
