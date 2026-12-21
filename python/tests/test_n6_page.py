"""N6: the spec's three page tests, in a browser (web/check_replay.py).
Skipped where Playwright or a Chromium-family browser is missing:
    pip install playwright     (then set CHROMIUM if no Chrome is on PATH)
"""

import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "web"))
sync_api = pytest.importorskip("playwright.sync_api")
import check_replay as C                                    # noqa: E402

pytestmark = pytest.mark.skipif(C.browser_path() is None, reason="no Chromium or Chrome found")


@pytest.fixture(scope="module")
def web():
    with C.site() as url, sync_api.sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=C.browser_path(), args=["--no-sandbox"])
        yield browser, url
        browser.close()


@pytest.fixture(scope="module", params=C.SCENES)
def scene(request):
    return request.param, C.R.read(C.ROOT / "web/replays" / (request.param + ".json"))


def test_every_number_traces_to_a_replay_field(web, scene):
    errors = []
    with C.opened(*web, dict(width=1360, height=900), errors) as page:
        assert C.check_traceable(page, *scene) > 500
    assert not errors


def test_each_button_lands_on_the_frame_its_text_describes(web, scene):
    errors = []
    with C.opened(*web, dict(width=1360, height=900), errors) as page:
        assert C.check_landing(page, *scene) >= 1
    assert not errors


def test_the_sweep_results_trace_to_their_file(web):
    errors = []
    with C.opened(*web, dict(width=1360, height=900), errors) as page:
        assert C.check_results(page) >= 40
        first = page.evaluate("viewer.state().scene")      # the page opens on a scene
        assert C.check_numbers(page, C.R.read(C.ROOT / "web/replays" / (first + ".json"))) >= 40
    assert not errors


@pytest.mark.parametrize("size", [(375, 812), (320, 640)])
def test_phone_width_without_script_errors(web, size):
    errors = []
    with C.opened(*web, dict(width=size[0], height=size[1]), errors) as page:
        C.check_small_screen(page, errors)
