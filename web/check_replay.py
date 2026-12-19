"""Optional end-to-end smoke test. Requires Playwright and Chromium."""
import os
from pathlib import Path
from shutil import which

from playwright.sync_api import sync_playwright

PAGE = Path(__file__).resolve().parents[1] / "python/out/n6/index.html"


def check_lab(page):
    def seek(t):
        page.locator("#clock").evaluate("""(slider,t) => {
          slider.value = t;
          slider.dispatchEvent(new Event('input'));
        }""", t)

    def painted():
        page.wait_for_function("""() => {
          const maps = [...document.querySelectorAll('#maps canvas')];
          return maps.length === 2 && maps.every(c =>
            c.width === Math.round(c.clientWidth * Math.min(devicePixelRatio, 2)) &&
            c.height > 150 && c.getContext('2d').getImageData(5,5,1,1).data[3] > 0);
        }""")

    assert page.is_visible("#lab")
    assert page.input_value("#clock") == "95"
    assert "00:00" in page.inner_text("#decisionLabel")
    assert "Sweep" in page.inner_text("#score h2")
    assert page.input_value("#alternative") == "Exit"
    page.select_option("#alternative", "Landmark")
    assert "Landmark" in page.inner_text("#score th:last-child >> nth=0")
    page.click("#compareToggle")
    painted()
    assert page.input_value("#peer") == "goal_only"
    seek(109.9)
    assert "126.9 m" in page.inner_text("#historyKey")
    page.click("#moments [data-t='110']")
    assert "0.28 kg more" in page.inner_text("#pairedCost")
    assert page.locator(".mapHead span").all_text_contents() == ["GPS available", "No GPS"]
    assert "126.9 m to 5.0 m" in page.inner_text("#observed")
    assert "5.0 m" in page.inner_text("#historyKey")
    page.click("#inspectTabs button:last-child")
    assert "01:41.2" in page.inner_text("#decisionLabel")
    assert page.input_value("#clock") == "110"
    page.click("#jumpPrev")
    assert page.input_value("#clock") == "101.2"
    page.keyboard.press("ArrowRight")
    assert page.input_value("#clock") == "130.2"
    page.keyboard.press("ArrowLeft")
    page.check("#stepPause")
    page.select_option("#rate", "60")
    page.click("#go")
    page.wait_for_function("document.querySelector('#clock').value === '130.2'")
    assert page.get_attribute("#go", "aria-label") == "Play"
    page.uncheck("#stepPause")
    page.locator("#question").click()
    page.keyboard.press("Space")
    page.wait_for_function("+document.querySelector('#clock').value > 130.2")
    page.keyboard.press("Space")
    assert page.get_attribute("#go", "aria-label") == "Play"
    seek(251)
    assert page.locator(".mapHead span").all_text_contents() == ["No GPS", "GPS available"]
    for layer in ("truth", "belief", "heat"):
        before = page.locator("#maps canvas").first.evaluate("c=>c.toDataURL()")
        page.uncheck("#" + layer)
        assert before != page.locator("#maps canvas").first.evaluate("c=>c.toDataURL()")
        page.check("#" + layer)
    page.select_option("#peer", "ce")
    assert "CE" in page.inner_text("#maps")
    page.click("#compareToggle")
    page.select_option("#pilot", "ce")
    assert "CE" in page.inner_text("#maps")
    page.select_option("#lessonSelect", "calibrate_edge")
    assert page.input_value("#clock") == "0"
    page.click("#moments [data-t='310.2']")
    assert "Possible target" in page.inner_text(".camera >> nth=0")
    page.locator("#clock").press("End")
    assert page.input_value("#clock") == "1650"
    page.locator("#clock").press("Home")
    assert page.input_value("#clock") == "0"
    page.click("#explain")
    assert page.is_visible("#guide")
    page.keyboard.press("Escape")
    # Shrink below the reserved map margins, then restore without a window resize.
    style = page.add_style_tag(content=".airMap canvas {height:80px!important}")
    seek(95)
    style.evaluate("s=>s.remove()")
    painted()
    for width in (1370, 1060, 890, 768, 390, 320):
        page.click("[data-view=compare]")
        page.set_viewport_size(dict(width=width, height=820))
        page.click("[data-view=lab]")
        painted()
        for fixture in ("denied_launch_3", "calibrate_edge"):
            page.select_option("#lessonSelect", fixture)
            page.locator("#score details").first.locator("summary").click()
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth"), width
            assert page.evaluate("""() => [...document.querySelectorAll('#maps canvas')].every(
              c => c.clientWidth === document.querySelector('#maps canvas').clientWidth)""")


def check_pilot(page):
    errors = []
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.set_default_timeout(6000)
    # Give localStorage an origin. No request leaves the browser.
    page.route("http://localhost:3000/**", lambda route: route.fulfill(
        path=str(PAGE), content_type="text/html; charset=utf-8"))
    page.goto("http://localhost:3000/#play")
    assert page.is_visible("#cockpit")
    assert page.locator("[data-kind]").count() == 13
    assert "Cell K9" in page.inner_text("#cellName")
    assert not page.is_visible("#debrief")
    page.click("#rules")
    page.click("#closeHelp")

    def move(k):
        page.click(f"[data-kind='{k}']")
        page.click("#commitMove")
        page.wait_for_function("""!document.querySelector('#commitMove').disabled ||
            !document.querySelector('#debrief').hidden""")

    def no_overflow():
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        assert not errors, errors

    page.click("[data-step='2']")
    move(2)
    assert "MOVE 2" in page.inner_text("#turnNo").upper()
    page.reload()
    assert "MOVE 2" in page.inner_text("#turnNo").upper()
    page.emulate_media(reduced_motion="reduce")
    for k in (2, 2, 2, 3, 8):
        move(k)
    assert "98.2%" in page.inner_text("#lastMove")
    move(12)
    assert "Target confirmed" in page.inner_text("#result")
    assert "1 / 1" in page.inner_text("#ratings")
    for agent in ("ce", "goal_only", "full"):
        page.select_option("#comparePilot", agent)
        assert page.locator(".replayPair svg").count() == 2
    page.click("#watch")
    page.wait_for_function("document.querySelector('#watch').textContent === 'Pause'")
    page.click("#watch")
    page.locator("#duelClock").press("Home")
    assert "00:00" in page.inner_text("#duelTime")
    for width in (1350, 900, 768, 390, 320):
        page.set_viewport_size({"width": width, "height": 840})
        no_overflow()
    page.click("#retry")
    no_overflow()
    move(11)
    assert page.is_disabled("[data-kind='11']")
    page.select_option("#sceneChoice", "landmark_detour")
    move(10)
    assert "Landmark readings" in page.inner_text("#lastMove")
    page.once("dialog", lambda dialog: dialog.accept())
    page.click("#restart")
    assert "MOVE 1 OF" in page.inner_text("#turnNo").upper()
    page.select_option("#sceneChoice", "reacquire_gps")
    for _ in range(12):
        move(9)
    assert page.is_visible("#debrief")
    assert "Return" in page.inner_text("#routes")
    # Reload an existing short-game save and distinguish seeing from confirming.
    page.evaluate("""localStorage.setItem('n6b-v1-reacquire_gps',
        JSON.stringify([2,2,2,2,8,2,2,3,9,10,12]))""")
    page.reload()
    rows = page.locator("#ratings tbody tr").evaluate_all(
        "rows => rows.map(row=>Array.from(row.cells,c=>c.textContent))")
    assert ["Confirmed targets", "0 / 2", "1 / 2"] in rows
    assert ["Readings over a target", "2", "4"] in rows
    assert ["True positive reports", "1", "4"] in rows
    assert ["Final belief in J13", "53.25%", "99.98%"] in rows
    assert ["Final belief in K14", "69.94%", "41.45%"] in rows
    no_overflow()
    page.select_option("#sceneChoice", "headwind_fuel")
    assert page.is_disabled("[data-kind='11']")
    for _ in range(7):
        move(8)
    assert "Out of fuel" in page.inner_text("#result")
    page.select_option("#sceneChoice", "calibrate_edge")
    assert page.is_disabled("[data-kind='11']")
    page.click("[data-view=lab]")
    assert page.is_visible("#lab")
    page.click("[data-view=pilot]")
    no_overflow()


def check(page):
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.set_content(PAGE.read_text(encoding="utf8"))
    check_lab(page)
    page.click("[data-view=compare]")
    assert "3 runs, tied in 10" in page.locator("#paired").inner_text()
    page.click("#example")
    page.select_option("#speed", "4")
    page.click("#play")
    page.wait_for_function('document.getElementById("seek").value >= 2')
    page.click("#play")
    page.locator("#seek").press("End")
    assert "visit 48" in page.locator("#event").inner_text()
    page.click("#prev")
    assert "visit 47" in page.locator("#event").inner_text()
    page.click("#next")
    page.click("[data-agent=goal_only]")
    assert page.locator("#run").input_value() == "goal_only"
    page.click("[data-view=compare]")
    page.locator("#seeds button").nth(4).click()
    assert page.locator("#seed").input_value() == "4"
    assert page.locator("#run").input_value() == "full"
    for width in (1220, 768, 375, 320):
        page.set_viewport_size(dict(width=width, height=840))
        for view in ("sweep", "scene", "compare"):
            page.click(f"[data-view={view}]")
            if view != "compare":
                count = page.evaluate("""() => {
                    const run = document.getElementById("run");
                    const seed = document.getElementById("seed");
                    const seek = document.getElementById("seek");
                    let count = 0;
                    for (const item of run.options) {
                        run.value = item.value;
                        run.dispatchEvent(new Event("change"));
                        for (const choice of seed.options) {
                            seed.value = choice.value;
                            seed.dispatchEvent(new Event("change"));
                            seek.value = seek.max;
                            seek.dispatchEvent(new Event("input"));
                            if (!document.getElementById("next").disabled)
                                throw Error("could not seek to end");
                            if (document.documentElement.scrollWidth > innerWidth)
                                throw Error("overflow at " + innerWidth);
                            count++;
                        }
                    }
                    return count;
                }""")
                assert count == (60 if view == "sweep" else 110)
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
    assert not errors, errors


if __name__ == "__main__":
    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=os.getenv("CHROMIUM") or which("chromium"))
        pilot = browser.new_page()
        check_pilot(pilot)
        pilot.close()
        check(browser.new_page())
        browser.close()
    print("Checked pilot missions, Flight lab at six widths and all 170 replay sequences at four widths.")
