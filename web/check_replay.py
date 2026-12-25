"""N6: the spec's three page tests, in a real browser.

1. Every number on the page traces to a replay field. Every text node (and
   every readable attribute) holding a digit must sit in an element stamped
   with a field path; the text must equal that field, formatted here in
   Python from the file as the Python reader decodes it; and a time-varying
   field must be read at the frame on show. Canvases may draw no digits.
2. Each scene button lands on the frame its text describes: the
   pre-registered predicate (experiments/n6_scenes.holds) is evaluated on
   the replay at the time the viewer reports. The facts the words rely on
   (`claims` in web/scenes.js) must be true of the file.
3. The page works at phone width with no script errors: no console or page
   errors, no sideways overflow, every button reachable, every canvas drawn.

    python web/check_replay.py            # builds the page, then checks it

Needs Playwright and a Chromium or Chrome (CHROMIUM=path to override).
tools/n6_mutants.py shows each check failing on a deliberate defect.
"""

import functools
import http.server
import os
import re
import sys
import tempfile
import threading
from contextlib import contextmanager
from decimal import ROUND_HALF_UP, Decimal
from pathlib import Path
from shutil import which

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from demos.demo_n6 import build                             # noqa: E402
from experiments import n6_scenes as N, n8_record as T, n9_record as X      # noqa: E402
from interface import replay as R                           # noqa: E402

SCENES = tuple(N.SCENES) + (T.SCENE, X.SCENE)
OWNER = {T.SCENE: T, X.SCENE: X}                            # else N: who wrote the scene's predicates
STRIPS = {T.SCENE: "#tstrips", X.SCENE: "#astrips"}         # else #strips
RESULTS = ROOT / "web/replays/n5_results.json"
FALLBACK = {"scene2": "closest", "scene3": "widest"}
PHONE = dict(width=375, height=812)
CANVASES = {None: ("map-full", "map-ce", "zoom-full", "zoom-ce", "wind-full", "wind-ce", "sigma", "fe", "prec"),
            T.SCENE: ("tmap-full", "tmap-rule", "tsure", "tview", "trisk"),
            X.SCENE: ("amap-full", "amap-detect", "aspeed", "ahaz", "aprec")}

WATCH_CANVAS = """
window.__drawn = [];
for (const f of ['fillText', 'strokeText']) {
  const old = CanvasRenderingContext2D.prototype[f];
  CanvasRenderingContext2D.prototype[f] = function (s, ...a) {
    if (/\\d/.test(s)) window.__drawn.push(String(s));
    return old.call(this, s, ...a);
  };
}"""
DIGITS = """() => {
  const out = [], walk = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT);
  for (let n; n = walk.nextNode();) {
    const e = n.parentElement;
    if (e.closest('script,style') || !/\\d/.test(n.data)) continue;
    const part = ['story', 'maps', 'timer', 'plan', 'sigmaRead', 'feRead', 'tsureRead', 'triskRead', 'aspeedRead', 'ahazRead', 'aprecRead'].find(k => e.closest('#' + k)) || '';
    out.push({text: n.data, f: e.dataset.f || null, fmt: e.dataset.fmt || null, part});
  }
  for (const e of document.querySelectorAll('*')) for (const k of ['aria-label', 'aria-valuetext', 'title', 'alt', 'placeholder'])
    if (/\\d/.test(e.getAttribute(k) || '')) out.push({text: e.getAttribute(k), f: null, fmt: null, part: 'attribute ' + k});
  if (/\\d/.test(document.title)) out.push({text: document.title, f: null, fmt: null, part: 'title'});
  return out;
}"""


# --------------------------------------------------------------- formatting
def _fixed(v, d):
    """JavaScript's toFixed: exact decimal of the double, halves away from 0."""
    s = str(Decimal(v).quantize(Decimal(1).scaleb(-d), rounding=ROUND_HALF_UP))
    return s[1:] if re.fullmatch(r"-0(\.0+)?", s) else s


def fmt(v, f):
    if f in ("f0", "f1", "f2", "f3"):
        return _fixed(v, int(f[1]))
    if f in ("pct0", "pct1"):
        return _fixed(100 * v, int(f[3])) + "%"
    if f in ("s1", "s2"):
        return ("+" if v > 0 else "") + _fixed(v, int(f[1]))
    if f == "n0":
        return f"{round(v):,}"
    if f in ("km", "km1"):
        return _fixed(v / 1000, 1 if f == "km1" else 0)
    if f == "clock":
        s = int(v)
        h, m = s // 3600, s // 60 % 60
        return (f"{h}:{m:02d}" if h else f"{m}") + f":{s % 60:02d}"
    if f == "hash":
        return v[:7]
    if f == "str":
        return str(v)
    raise AssertionError(f"unknown format {f}")


def field(doc, path):
    v = {"n5": n5()} if path.startswith("n5.") else {"n8": n8()} if path.startswith("n8.") else \
        {"n9": n9()} if path.startswith("n9.") else doc
    for k in re.findall(r"[^.\[\]]+", path):
        v = v[int(k)] if isinstance(v, list) else v[k]
    return v


@functools.lru_cache(None)
def n5():
    """The sweep results the page reads, checked against the sweep file they
    were computed from (python -m experiments.n5_results writes them)."""
    import hashlib
    import json
    doc = json.loads(RESULTS.read_text(encoding="utf8"))
    src = (ROOT / doc["source"]["file"]).read_bytes()
    assert hashlib.sha256(src).hexdigest() == doc["source"]["sha256"], \
        "n5_results.json was computed from another version of the sweep file"
    return doc


def _results(name):
    import hashlib
    import json
    doc = json.loads((ROOT / "web/replays" / name).read_text(encoding="utf8"))
    src = (ROOT / doc["source"]).read_bytes().replace(b"\r\n", b"\n")
    assert hashlib.sha256(src).hexdigest() == doc["source_sha256"], f"{name} was computed from other runs"
    return doc


@functools.lru_cache(None)
def n8():
    """The same for the traffic results (python -m experiments.n8_results)."""
    return _results("n8_results.json")


@functools.lru_cache(None)
def n9():
    """The same for the reflex results (python -m experiments.n9_results)."""
    return _results("n9_results.json")


# ------------------------------------------------------------------ checks
def check_numbers(page, doc):
    """Test 1, for the frame on show. Returns how many numbers it checked."""
    state, seen = page.evaluate("viewer.state()"), page.evaluate(DIGITS)
    drawn = page.evaluate("window.__drawn")
    assert not drawn, f"a canvas draws digits: {drawn[:3]}"
    t = state["time"]
    for n in seen:
        assert n["f"], f"number with no replay field in {n['part'] or 'the page'}: {n['text'].strip()!r}"
        want = fmt(field(doc, n["f"]), n["fmt"])
        assert n["text"] == want, f"{n['f']}: the page says {n['text']!r}, the replay {want!r}"
        # the frame: moving fields must be read at the time on show
        m = re.fullmatch(r"(runs\.\w+\.(?:truth|score|free_energy|mission\.belief|reflex\.log))\.(\w+)\[(\d+)\]", n["f"])
        if m and n["part"] != "story":
            col, i = field(doc, m[1]), int(m[3])
            now = R.at(col["t"], t)
            extreme = col[m[2]][i] in (max(col[m[2]]), min(col[m[2]])) and n["part"] in (
                "sigmaRead", "feRead")
            total = n["part"] == "timer" and i == len(col["t"]) - 1
            assert i == now or extreme or total, f"{n['f']} shown at t={t}, frame is {now}"
            if n["part"] == "plan":
                assert n["f"].split(".")[1] == state["agent"], f"{n['f']} is not the selected agent's"
        m = re.match(r"runs\.(\w+)\.mission\.decisions\[(\d+)\]", n["f"])
        if m and n["part"] != "story":
            assert m[1] == state["agent"] and int(m[2]) == N.decision_at(doc["runs"][m[1]], t)[0], \
                f"{n['f']} is not the decision in force at t={t}"
        # the tactical streams, each at its own rate
        m = re.match(r"runs\.(\w+)\.(traffic|tactical)\.(?:intruders\[\d+\]\.)?(\w+)\[(\d+)\]", n["f"])
        if m and n["part"] != "story":
            s = doc["runs"][m[1]][m[2]]
            ts = [p["t"] for p in s["plans"]] if m[3] in ("plans", "separation_risk") else s["t"]
            assert int(m[4]) == R.at(ts, t), f"{n['f']} shown at t={t}, frame is {R.at(ts, t)}"
            if n["part"] == "plan":
                assert m[1] == state["agent"], f"{n['f']} is not the selected agent's"
    return len(seen)


def seek(page, t):
    page.locator("#clock").evaluate(
        "(e, t) => { e.value = t; e.dispatchEvent(new Event('input')); }", t)


def open_scene(page, name):
    page.click(f"#scenes [data-scene={name}]")
    page.wait_for_function("n => viewer.state().scene === n && "
                           "document.getElementById('viewer').getAttribute('aria-busy') === 'false'",
                           arg=name)


def check_traceable(page, name, doc):
    n = 0
    open_scene(page, name)
    page.evaluate("document.querySelectorAll('details').forEach(d => d.open = true)")
    end = page.evaluate("viewer.state().end")
    for share in (0.0, 0.137, 0.5, 0.811, 1.0):
        seek(page, round(share * end, 1))
        for agent in reversed(doc["runs"]):                # ends on the agent that scores plans
            page.click(f"#plan [data-agent={agent}]")
            n += check_numbers(page, doc)
        rows = page.locator("#plan [data-row]")
        if rows.count():                                    # no plans before anything is tracked
            rows.nth(rows.count() - 1).click()
            n += check_numbers(page, doc)
    page.uncheck("#truth")
    n += check_numbers(page, doc)
    page.check("#truth")
    return n


def check_landing(page, name, doc):
    """Test 2."""
    open_scene(page, name)
    scene, runs = doc["scene"], doc["runs"]
    words = page.evaluate("n => SCENES[n]", name)
    for path, want in words["claims"]:
        assert field(doc, path) == want, f"{name}: the text relies on {path} = {want}"
    assert sum(m[0] == scene["main"] for m in words["moments"]) == 1
    by = {m["id"]: m for m in scene["moments"]}
    landed = 0
    for moment, label in words["moments"]:
        button = page.locator(f"[data-moment={moment}]")
        if by[moment]["t"] is None:
            assert button.count() == 0 and f"{label}: did not happen" in page.inner_text("#story")
            continue
        seek(page, 0.37 * page.evaluate("viewer.state().end"))        # land from elsewhere
        button.click()
        s = page.evaluate("viewer.state()")
        predicate = moment if by[moment]["happened"] else FALLBACK[name]
        assert OWNER.get(name, N).holds(predicate, runs, s["time"]), \
            f"{name}: button {label!r} landed at t={s['time']}, which is not {predicate!r}"
        assert s["agent"] == by[moment]["run"]
        check_numbers(page, doc)
        landed += 1
    return landed


def check_results(page):
    """The results section: every claim its words rest on holds, and its
    numbers trace (they are on the page throughout, so check_numbers sees them
    at every frame too). Returns how many numbers it shows."""
    total = 0
    for box, name, least in (("#results", "RESULTS", 40), ("#traffic-results", "TRAFFIC", 40),
                             ("#reflex-results", "REFLEX", 60)):
        page.wait_for_function("q => document.querySelector(q + ' h2') !== null", arg=box)
        for path, want in page.evaluate(name + ".claims"):
            assert field({}, path) == want, f"results: the text relies on {path} = {want}"
        shown = page.evaluate("q => [...document.querySelectorAll(q + ' [data-f]')].length", box)
        assert shown >= least, f"{box}: only {shown} numbers shown"
        total += shown
    return total


def check_small_screen(page, errors):
    """Test 3, at the page's current size."""
    # neither the page nor any box that hides its overflow may be too narrow
    fits = """document.documentElement.scrollWidth <= innerWidth && [...document.querySelectorAll(
      '#maps, .pane, .under, .intent, .picks, .picks div, .rows, #story, .findings, #plan')].every(e => e.scrollWidth <= e.clientWidth + 1)"""
    for b in page.locator("#scenes button").all():
        name = b.get_attribute("data-scene")
        b.click()                                          # Playwright fails if it is covered
        page.wait_for_function("n => viewer.state().scene === n && document.getElementById("
                               "'viewer').getAttribute('aria-busy') === 'false'", arg=name)
        assert page.evaluate(fits), f"{name}: overflows sideways"
        if name not in SCENES:
            assert "not built yet" in page.inner_text("#story")
            assert not page.is_visible("#maps") and not page.is_visible("#transport")
            continue
        for m in page.locator("[data-moment]").all():
            m.click()
            assert page.evaluate(fits), f"{name}: overflows sideways"
        for c in CANVASES.get(name, CANVASES[None]):
            colours = page.locator("#" + c).evaluate("""c => {
              const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data, s = new Set();
              for (let i = 0; i < d.length; i += 4) s.add(d[i] + ',' + d[i+1] + ',' + d[i+2] + ',' + d[i+3]);
              return s.size; }""")
            assert colours > 5, f"{name}: canvas {c} is blank"
        if name not in STRIPS:
            assert "traffic stream is empty" in page.inner_text("#tactical")
        for q in ("#strips", *STRIPS.values()):
            assert page.is_visible(q) == (q == STRIPS.get(name, "#strips")), f"{name}: {q}"
        seek(page, 0)
        page.click("#go")
        page.wait_for_function("viewer.state().time > 1")
        page.click("#go")
        assert not page.evaluate("viewer.state().playing")
        t = page.evaluate("viewer.state().time")
        page.click("#next")
        assert page.evaluate("viewer.state().time") > t
    assert not errors, errors


# ----------------------------------------------------------------- browser
def browser_path():
    return os.getenv("CHROMIUM") or next(filter(None, map(which, (
        "chromium", "google-chrome", "chromium-browser", "chrome", "msedge"))), None)


@contextmanager
def site(web=ROOT / "web"):
    """Build into a temporary folder and serve it."""
    class Quiet(http.server.SimpleHTTPRequestHandler):
        def log_message(self, *a):
            pass
    with tempfile.TemporaryDirectory() as tmp:
        build(tmp, web)
        srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Quiet, directory=tmp))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            yield f"http://127.0.0.1:{srv.server_port}/"
        finally:
            srv.shutdown()
            srv.server_close()


@contextmanager
def opened(browser, url, size, errors):
    page = browser.new_page(viewport=size)
    page.set_default_timeout(15000)
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
    page.add_init_script(WATCH_CANVAS)
    page.goto(url)
    page.wait_for_selector("#viewer[aria-busy=false]", state="attached")
    page.wait_for_selector("#results h2, #results .error", state="attached")
    try:
        yield page
    finally:
        page.close()


def main():
    from playwright.sync_api import sync_playwright
    docs = {n: R.read(ROOT / "web/replays" / (n + ".json")) for n in SCENES}
    with site() as url, sync_playwright() as pw:
        b = pw.chromium.launch(executable_path=browser_path(), args=["--no-sandbox"])
        errors = []
        with opened(b, url, dict(width=1360, height=900), errors) as page:
            n = sum(check_traceable(page, k, d) for k, d in docs.items())
            print(f"1. {n} numbers traced to replay fields")
            k = sum(check_landing(page, k, d) for k, d in docs.items())
            print(f"2. {k} buttons land on their frames; every claim holds")
            print(f"   results: {check_results(page)} numbers, every claim holds")
        for w, h in ((375, 812), (320, 640), (768, 1024), (1360, 900)):
            with opened(b, url, dict(width=w, height=h), errors) as page:
                check_small_screen(page, errors)
            print(f"3. {w} x {h}: no errors, no overflow, every stream drawn")
        assert not errors, errors
        b.close()


if __name__ == "__main__":
    main()
