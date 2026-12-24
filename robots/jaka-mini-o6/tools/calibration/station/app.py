#!/usr/bin/env python3
"""JAKA web calibration station: one Flask service mounting each calibration step as a page (runs on the host, no ROS).

    bash tools/calibration/setup_venv.sh        # requires Python 3.10 (jkrc.so)
    cd tools/calibration
    .venv/bin/python station/app.py --port 8080
    # open http://<host-ip>:8080 in a browser

Pages:
    /            overview: artifact status for each step; enter steps from here
    /intrinsics  camera intrinsics (chessboard; raw image, no undistortion; can also import from manifest)
    /handeye     hand-eye calibration (2D homography; image already undistorted with intrinsics)
    /verify      verify: click a point, move the arm tip there, eyeball whether it lands right

During calibration **robonix must be stopped** (camera/controller exclusive; jkrc direct), e-stop at hand, workspace clear.
Exit with Ctrl-C (not kill: unreleased UVC leads to "opens but produces no frames").
"""
import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent          # tools/calibration/station
TOOL = ROOT.parent                              # tools/calibration (calib_arm / config.yaml / camera live here)
sys.path.insert(0, str(ROOT))                   # common/ paths/ steps/ vision/
sys.path.insert(0, str(TOOL))                   # calib_arm / utils / camera

from flask import Flask, jsonify, redirect, request  # noqa: E402

import paths  # noqa: E402
from common.rig import Rig  # noqa: E402
from common.robot.jaka import JakaArm  # noqa: E402
from common.ui import card_html, page  # noqa: E402
from steps import STEP_CLASSES  # noqa: E402
from vision.orb import OrbCamera  # noqa: E402

app = Flask(__name__)
app.site_name = "JAKA Calibration Station"
rig = Rig(camera_factory=OrbCamera, arm_factory=JakaArm, paths=paths)
STEPS = [cls() for cls in STEP_CLASSES]

for _step in STEPS:
    _step.mount(app, rig, STEPS)


def _step_by_owner(owner: str):
    return next((s for s in STEPS if s.name == owner), None)


@app.get("/")
def home():
    rig_status = rig.status()
    cards = [card_html(step) for step in STEPS]
    head = (
        f'<h1>JAKA Calibration Station</h1><div class="desc">Steps: intrinsics → hand-eye → measure_z → verify. '
        f"While calibrating, robonix must be stopped (camera/controller exclusive), e-stop at hand, workspace clear. "
        f"After calibrating, copy the values into both manifests (robonix_manifest.yaml and .local.yaml). "
        f"The hand-eye step always uses the undistorted image, matching runtime.</div>"
        f'<div class="status">Hardware owner: <b>{rig_status["owner"] or "idle"}</b> '
        f'camera: <b>{"open" if rig_status["camera_open"] else "closed"}</b> '
        f'intrinsics: <b>{"calibrated" if rig_status["has_intrinsics"] else "not calibrated"}</b>'
        + (' (step ended, camera/arm released; do any action on a step to restart)'
           if rig_status["released"] else "") +
        '</div>'
    )
    return page("Overview", f'{head}<div class="grid">{"".join(cards)}</div>', STEPS, active="")


@app.get("/api/rig")
def api_rig():
    return jsonify(rig.status())


@app.post("/rig/take")
def rig_take():
    """Force-takeover hardware (the page button): push out another step and take ownership."""
    owner = (request.get_json(silent=True) or {}).get("owner", "")
    step = _step_by_owner(owner)
    if step is None:
        return jsonify({"ok": False, "error": f"unknown step: {owner}"}), 400
    try:
        rig.acquire(owner, force=True)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "error": str(e)}), 500
    return jsonify({"ok": True, "owner": owner})


@app.post("/rig/release")
def rig_release():
    owner = (request.get_json(silent=True) or {}).get("owner", "")
    try:
        rig.release(owner)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "error": str(e)}), 500
    return jsonify({"ok": True})


@app.get("/favicon.ico")
def favicon():
    return redirect("/", code=302)


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="JAKA web calibration station (single Flask service on the host)")
    ap.add_argument("--host", default="0.0.0.0", help="bind address; default all interfaces (reachable from LAN/phone)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--debug", action="store_true", help="Flask debug mode (restarts the process)")
    return ap.parse_args()


def main():
    args = parse_args()
    print("=" * 56, flush=True)
    print("JAKA calibration station: http://<host-ip>:%d (open locally at http://127.0.0.1:%d)"
          % (args.port, args.port), flush=True)
    print("Artifacts dir: %s" % os.path.relpath(TOOL, os.getcwd()), flush=True)
    print("Reminder: robonix must be stopped (camera/controller exclusive); exit with Ctrl-C, not kill.", flush=True)
    print("=" * 56, flush=True)
    app.run(host=args.host, port=args.port, threaded=True, debug=args.debug, use_reloader=False)


if __name__ == "__main__":
    main()
