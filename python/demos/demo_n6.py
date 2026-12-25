"""N6: build the replay page from the recorded scenes.

    python -m demos.demo_n6              # writes out/n6/ (index.html, replays/)
    python -m demos.demo_n6 --serve      # and opens it at http://localhost:8000

The page is static: index.html plus one replay file per scene, loaded when
its button is pressed. Copy out/n6/ to any web host. It runs no model; the
recordings come from experiments/n6_scenes.py.
"""

import argparse
import functools
import http.server
import re
import shutil
import webbrowser
from pathlib import Path

from interface import replay

ROOT = Path(__file__).resolve().parents[2]
DEFAULT = ROOT / "python/out/n6"
PARTS = {"__CSS__": "lab.css", "__SCENES_JS__": "scenes.js", "__TRAFFIC_JS__": "traffic.js",
         "__APPROACH_JS__": "approach.js", "__FLIGHT_JS__": "flight.js"}


def build(dest=DEFAULT, web=ROOT / "web"):
    html = (web / "replay.html").read_text(encoding="utf8")
    for marker, name in PARTS.items():
        assert html.count(marker) == 1, marker
        html = html.replace(marker, (web / name).read_text(encoding="utf8"))
    dest = Path(dest)
    shutil.rmtree(dest / "replays", ignore_errors=True)
    (dest / "replays").mkdir(parents=True)
    named = re.findall(r"^  (scene\d+): \{", (web / "scenes.js").read_text(encoding="utf8"), re.M)
    for name in named:
        src = web / "replays" / (name + ".json")
        replay.read(src)                               # refuses anything but schema 1.0
        shutil.copyfile(src, dest / "replays" / src.name)
    for name in ("n5_results.json", "n8_results.json", "n9_results.json"):
        shutil.copyfile(web / "replays" / name, dest / "replays" / name)
    (dest / "index.html").write_text(html, encoding="utf8")
    return dest


def serve(dest, port=8000):
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=str(dest))
    with http.server.ThreadingHTTPServer(("127.0.0.1", port), handler) as srv:
        url = f"http://localhost:{port}"
        print(f"{url}  (Ctrl+C stops it)")
        webbrowser.open(url)
        srv.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", type=Path, default=DEFAULT)
    ap.add_argument("--serve", action="store_true")
    a = ap.parse_args()
    print(build(a.output))
    if a.serve:
        serve(a.output)
