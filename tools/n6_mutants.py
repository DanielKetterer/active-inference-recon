"""N6: each test can fail. Applies one deliberate defect at a time, runs the
tests that should catch it, restores the file, and prints CAUGHT or NOT
CAUGHT. Run from python/ (the page mutants need Playwright and a browser):

    python ../tools/n6_mutants.py                    # all (a few minutes)
    python ../tools/n6_mutants.py "hardcoded number"
"""
import os
import subprocess
import sys

REP, SCN, PAGE = "tests/test_n6_replay.py", "tests/test_n6_scenes.py", "tests/test_n6_page.py"
R, J, S = "interface/replay.py", "../web/flight.js", "../web/scenes.js"
MUT0 = {
 # recording must not touch the mission
 "recorder advances the filter": ("sim/mission.py", "            recorder(t, s, w)\n",
   "            recorder(t, s, w)\n            agent.ekf.predict_to(t)\n", REP, "does_not_change"),
 "recorder uses up one sensor noise draw": ("sim/mission.py", "            recorder(t, s, w)\n",
   "            recorder(t, s, w)\n            t == 0.0 and rng.random()\n", REP, "does_not_change"),
 # schema
 "reader accepts any version": (R, 'or doc.get("schema") != SCHEMA:\n        got',
   'or "schema" not in doc:\n        got', REP, "refuses"),
 "truth logged at 1 Hz": (R, "self.next_t += 1.0 / TRUTH_HZ", "self.next_t += 1.0", REP, "rates"),
 "last tick dropped": (R, "([self.last] if self.last is not self.rows[-1] else [])", "[]", REP, "rates"),
 "camera updates left out of free energy": (R, 'rows += [(v["t"], FE_KINDS', 'rows += [] and [(v["t"], FE_KINDS',
   REP, "rates"),
 "differences start one late": (R, "np.diff(k, prepend=0).tolist()", "np.diff(k, prepend=k[:1]).tolist()",
   REP, "round_trip or encoding"),
 "sparse map drops small changes": (R, "            if p != shown[y, x]:", "            if abs(p - shown[y, x]) > 0.002:",
   REP, "sparse_map"),
 "map one look behind": (R, '["looks"][:n_looks]', '["looks"][:max(n_looks - 1, 0)]', REP, "sparse_map"),
 "one-sigma ellipse called 95%": (R, '"major": np.sqrt(CHI2_95 *', '"major": np.sqrt(1.0 *', REP, "ellipse"),
 "a G term not logged": (R, '"terms": {k: _r(T[k][i], 4) for k in TERMS}', '"terms": {k: _r(T[k][i], 4) for k in TERMS[1:]}',
   REP, "every_term"),
 "baselines scored as the flying agent": (R, 'G = G_of(d["terms"], k)', 'k0, k = k, "full"; G = G_of(d["terms"], k); k = k0',
   REP, "baseline_picks or every_term"),
 "accuracy with the wrong sign": (R, 'f["complexity"], f["accuracy"],', 'f["complexity"], -f["accuracy"],', REP, "free_energy"),
 "threat dwell counted while outside": (R, "        if self._inside:  ", "        if True:  ", REP, "truth_stream"),
 # scenes
 "find is off by one decision": ("experiments/n6_scenes.py", '    if moment == "calibrated":\n        t0 = _step_out(full)',
   '    if moment == "calibrated":\n        t0 = 300.0 + (_step_out(full) or 0) * 9', SCN, "scene_block or predicate"),
 # the three page tests
 "hardcoded number": (J, "['Wind, true', truth ? num(`${p}.meta.truth.wind_speed`, 'f1') + ' m/s'", "['Wind, true', truth ? '5.0 m/s'",
   PAGE, "traces"),
 "number computed in the page": (J, "function num(p, fmt) {\n    const v = path(p);", "function num(p, fmt) {\n    let v = path(p); if (p.includes('fuel_left')) v += .1;",
   PAGE, "traces"),
 "stale frame": (J, "['Fuel left', num(`${p}.truth.fuel_left[${i}]`", "['Fuel left', num(`${p}.truth.fuel_left[${Math.max(i - 1, 0)}]`",
   PAGE, "traces"),
 "stale decision": (J, "if (key === panelKey) return;", "if (panelKey) return;", PAGE, "traces"),
 "digit drawn on a canvas": (J, "'Tactical, no other traffic in this flight'", "'Tactical, level 2'", PAGE, "traces"),
 "number in the prose": (S, "against a threat zone kilometres across", "against a threat zone 10 km across", PAGE, "traces"),
 "button lands five seconds late": (J, "seek(+b.dataset.t);\n    };", "seek(+b.dataset.t + 5);\n    };", PAGE, "lands"),
 "buttons share the first moment's frame": (J, 'data-t="${f.t}"', 'data-t="${S.moments[0].t}"', PAGE, "lands"),
 "text claims an orbit": (S, "['scene.report.orbit_outside', false]", "['scene.report.orbit_outside', true]", PAGE, "lands"),
 "script throws on narrow screens": (J, "  function drawStrips() {\n", "  function drawStrips() {\n    if (innerWidth < 500) null.x;\n",
   PAGE, "phone"),
 "table too wide for a phone": ("../web/lab.css", "table{border-collapse:collapse;width:100%", "table{border-collapse:collapse;min-width:460px", PAGE, "phone"),
 "results number typed in": (S, "{{n5.agents.lawnmower.failures|f0}} times", "208 times", PAGE, "sweep_results"),
 "results read from another cell": ("experiments/n5_results.py", 'row("H5.9c", diff(HARDEST, "full", "goal_only", "targets_detected"))',
   'row("H5.9c", diff(EASIEST, "full", "goal_only", "targets_detected"))', "tests/test_n5_results.py", "match"),
 "a strip is never drawn": (J, "cached($('prec'), id + agent, (q, w, h) => {", "cached($('prec'), id + agent, (q, w, h) => { return;", PAGE, "phone"),
}


def main(names):
    missed = 0
    for name, (path, old, new, test, k) in ({n: MUT0[n] for n in names} or MUT0).items():
        with open(path, "rb") as fh:
            raw = fh.read()
        src = raw.decode("utf8").replace("\r\n", "\n")       # Windows checkouts
        assert src.count(old) == 1, (name, src.count(old))
        with open(path, "w", encoding="utf8", newline="") as fh:
            fh.write(src.replace(old, new))
        try:
            r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x", test, "-k", k, "-p", "no:cacheprovider"],
                               capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS="1"))
            last = r.stdout.strip().splitlines()[-1]
            # exit 1 is a failing test; anything else means the tests never ran
            verdict = {0: "NOT CAUGHT", 1: "CAUGHT"}.get(r.returncode, "DID NOT RUN")
            verdict = "SKIPPED" if "passed" not in last and "failed" not in last and "skipped" in last else verdict
            why = next((ln for ln in r.stdout.splitlines() if ln.startswith("E  ")), "")
            missed += verdict != "CAUGHT"
            print(f"{name:42s} {verdict}: {why[:110]}", flush=True)
        finally:
            with open(path, "wb") as fh:
                fh.write(raw)
    print(f"{missed} not caught" if missed else "every mutant caught")
    return missed


if __name__ == "__main__":
    sys.exit(bool(main(sys.argv[1:])))
