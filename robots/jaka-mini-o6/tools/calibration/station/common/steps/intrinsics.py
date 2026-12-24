# Description: camera intrinsics calibration (chessboard) — shared implementation, artifact paths bound by the deployment (station/steps/intrinsics.py).
#
# The image is **raw** (cannot be undistorted, or distortion cannot be calibrated). Where captured images and solved K/D are stored
# is decided by the subclass-bound `paths` (the deployment's station/paths.py); this file does not hard-code paths.
import cv2
import numpy as np
from flask import jsonify, request

from common.chessboard import (calibrate_from_images, compute_per_view_errors,
                               detect_chessboard_points, focal_uncertainty_warning)
from common.ui import Step, stream_response

# Defaults match the two A4/A3 boards in tools/calibration/boards/ (12×8 squares → 11×7 inner corners)
DEFAULTS = {"cols": 11, "rows": 7, "min_images": 10}


class IntrinsicsStep(Step):
    name = "intrinsics"
    title = "Intrinsics"
    desc = ("Move the chessboard through poses in front of the camera (tilt, rotate, translate, covering all parts of the frame); "
            "click Capture when the full chessboard is detected. 10~20 images recommended, then click Solve. "
            "You can also use Import intrinsics from manifest to reuse the manifest's AIIT intrinsics.")
    needs = ("camera", "arm")
    # Bound by subclass: this deployment's paths module (CAMERA_MATRIX / DIST_COEFFS / INTRINSICS_IMAGES)
    paths = None

    def __init__(self):
        super().__init__()
        self.result = None       # {"rms": float, "per_view": [(name, err)], "K":..., "D":..., "warning": str|None}
        self.hint = "The full chessboard must be visible in the image before clicking Capture."
        self._grab_error = None  # latest frame-grab failure reason (not raised in the stream; kept for hints)

    # ---------- page ----------

    def html(self) -> str:
        return f"""
<div class="row">
  <div class="col"><img class="stream" src="/{self.name}/stream" alt="camera"></div>
  <div class="col">
    <!-- Two separate blocks: msg=button action result (stays until the next action), hint=polled status -->
    <div id="msg" class="status" style="display:none"></div>
    <div id="hint" class="status">{self.hint}</div>
    <div class="kv">Captured: <b id="count">0</b> images · current frame: <b id="det">-</b> ·
      intrinsics files: <b id="has">{'present' if self._has_files() else 'none'}</b></div>
    <p>
      <input id="cols" type="number" value="{DEFAULTS['cols']}" style="width:5em" title="columns (inner corners)">
      <input id="rows" type="number" value="{DEFAULTS['rows']}" style="width:5em" title="rows (inner corners)">
      <span class="kv">columns × rows (inner corners)</span>
    </p>
    <p class="kv">columns × rows are the <strong>number of inner corners</strong>, not squares — a 12×8-square board uses <b>11 × 7</b> (20×14 uses 19 × 13).
      Entering the square count finds no corners at all. Square size is not needed: it only scales the solved board pose, not K/D.</p>
    <p>
      <button class="primary" onclick="act('capture')">Capture current frame</button>
      <button onclick="act('solve')">Solve K/D</button>
      <button onclick="act('import_manifest')">Import intrinsics from manifest</button>
      <button onclick="act('write_manifest')">Write to manifest (K / D)</button>
      <button class="danger" onclick="if(confirm('Delete all captured images?')) act('reset')">Clear images</button>
    </p>
    <h2>Solve result</h2>
    <div class="mono" id="res">-</div>
  </div>
</div>
<script>
function params() {{
  return {{ cols: +document.getElementById("cols").value,
            rows: +document.getElementById("rows").value,
            }};
}}
async function act(what) {{
  const j = await (await fetch("/{self.name}/" + what,
      {{method: "POST", headers: {{"Content-Type": "application/json"}},
        body: JSON.stringify(params())}})).json();
  const el = document.getElementById("msg");
  el.style.display = "block";
  el.textContent = j.hint || j.error || "";
  el.className = "status " + (j.ok ? "ok" : "err");
  tick();
}}
async function tick() {{
  try {{
    // Include the input cols×rows: otherwise the server uses defaults and the page always shows "not detected"
    const q = new URLSearchParams(params()).toString();
    const s = await (await fetch("/{self.name}/state?" + q)).json();
    document.getElementById("count").textContent = s.count;
    document.getElementById("det").textContent = s.detected ? "complete chessboard detected ✓" : "no complete chessboard detected";
    document.getElementById("has").textContent = s.has_files ? "present" : "none";
    document.getElementById("res").textContent = s.result_text || "-";
    if (s.hint) {{
      const el = document.getElementById("hint");
      el.textContent = s.hint;
      el.className = "status " + (s.ok ? "ok" : "err");
    }}
  }} catch (e) {{}}
}}
setInterval(tick, 900); tick();
</script>"""

    # ---------- helpers ----------

    def _pattern(self, params: dict):
        return (int(params.get("cols", DEFAULTS["cols"])), int(params.get("rows", DEFAULTS["rows"])))

    def _images(self) -> list[str]:
        d = self.paths.INTRINSICS_IMAGES
        return sorted(str(p) for p in d.glob("calib_*.png")) if d.exists() else []

    def _has_files(self) -> bool:
        return self.paths.CAMERA_MATRIX.exists() and self.paths.DIST_COEFFS.exists()

    def _grab(self):
        """Fetch a raw frame; returns None when the camera is unavailable (not owned/released/open failed).

        The MJPEG stream runs in a generator; exceptions drop the stream, so swallow them into None.
        """
        try:
            return self.rig.camera(raw=True).get_frames()["color"]
        except Exception as e:  # noqa: BLE001
            self._grab_error = str(e)
            return None

    # ---------- actions ----------

    def register(self) -> None:
        app = self.app

        @app.get(f"/{self.name}/stream")
        def _stream():
            return stream_response(lambda: self._grab())

        @app.get(f"/{self.name}/state")
        def _state():
            # Polling is read-only and does not claim: claiming would re-take ownership within 900ms after "end this step",
            # so other pages always see this one holding it (hit on site 2026-11-18). Real claiming happens in
            # click actions (capture/solve/import_manifest).
            owner = self.rig.owner()
            if owner and owner != self.name:
                return jsonify({"ok": False, "hint": f"'{owner}' is using the camera/arm.",
                                "count": len(self._images()), "detected": False,
                                "has_files": self._has_files(),
                                "result_text": self._result_text()})
            if self.rig.released():
                return jsonify({"ok": False, "hint": "This step has ended (camera/arm released). Click Capture current frame to restart.",
                                "count": len(self._images()), "detected": False,
                                "has_files": self._has_files(),
                                "result_text": self._result_text()})
            params = {"cols": request.args.get("cols", DEFAULTS["cols"]),
                      "rows": request.args.get("rows", DEFAULTS["rows"])}
            try:
                frame = self._grab()
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "hint": f"frame grab failed: {e}", "count": len(self._images()),
                                "detected": False, "has_files": self._has_files(),
                                "result_text": self._result_text()})
            pattern = self._pattern(params)
            detected = frame is not None and detect_chessboard_points(frame, pattern) is not None
            hint = ("Complete chessboard detected; ready to capture." if detected
                    else "No complete chessboard detected (keep all edges in frame, avoid steep tilt, even lighting).")
            return jsonify({"ok": detected, "hint": hint, "count": len(self._images()),
                            "detected": detected, "has_files": self._has_files(),
                            "result_text": self._result_text()})

        @app.post(f"/{self.name}/capture")
        def _capture():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            params = request.get_json(silent=True) or {}
            pattern = self._pattern(params)
            frame = self._grab()
            if frame is None:
                return jsonify({"ok": False, "error": "no frame captured"})
            if detect_chessboard_points(frame, pattern) is None:
                return jsonify({"ok": False, "error": "no complete chessboard detected; image not saved"})
            self.paths.INTRINSICS_IMAGES.mkdir(parents=True, exist_ok=True)
            path = self.paths.INTRINSICS_IMAGES / f"calib_{len(self._images()):03d}.png"
            cv2.imwrite(str(path), frame)
            print(f"Captured: {path}", flush=True)
            return jsonify({"ok": True, "hint": f"Captured image #{len(self._images())}: {path.name}",
                            "count": len(self._images())})

        @app.post(f"/{self.name}/solve")
        def _solve():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            params = request.get_json(silent=True) or {}
            pattern = self._pattern(params)
            images = self._images()
            min_images = int(params.get("min_images", DEFAULTS["min_images"]))
            if len(images) < min_images:
                return jsonify({"ok": False, "error": f"too few images ({len(images)} < {min_images})"})
            try:
                K, D, rms = calibrate_from_images(images, pattern)
                self.paths.INTRINSICS_DIR.mkdir(parents=True, exist_ok=True)
                np.save(self.paths.CAMERA_MATRIX, K)
                np.save(self.paths.DIST_COEFFS, D)
                per_view = list(zip([p.rsplit("/", 1)[-1] for p in images],
                                    compute_per_view_errors(images, pattern, K, D)))
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"solve failed: {e}"})
            # Also check whether these photos constrain focal length (slow; once per solve)
            warning = focal_uncertainty_warning(images, pattern)
            self.result = {"rms": rms, "per_view": per_view, "K": K.tolist(),
                           "D": D.ravel().tolist(), "warning": warning}
            print("Intrinsics calibration done: RMS=%.6f px -> %s" % (rms, self.paths.CAMERA_MATRIX), flush=True)
            return jsonify({"ok": True, "hint": f"Solve done: RMS={rms:.4f} px",
                            "result_text": self._result_text()})

        @app.post(f"/{self.name}/import_manifest")
        def _import_manifest():
            """Deployment addition: when the manifest already has authoritative intrinsics (AIIT data), write them to .npy in one click.

            Reads the manifest only, writes only the gitignored intrinsics-data/ — claims no hardware, edits no manifest.
            """
            try:
                K, D, src = self.paths.read_manifest_intrinsics()
                self.paths.INTRINSICS_DIR.mkdir(parents=True, exist_ok=True)
                np.save(self.paths.CAMERA_MATRIX, K)
                np.save(self.paths.DIST_COEFFS, D)
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"import failed: {e}"})
            self.hint = f"Imported intrinsics from {src} (fx={K[0, 0]:.2f} fy={K[1, 1]:.2f})."
            return jsonify({"ok": True, "hint": self.hint, "result_text": self._result_text()})

        @app.post(f"/{self.name}/write_manifest")
        def _write_manifest():
            """Write existing intrinsics (just solved or imported .npy) back into both manifests."""
            if not self._has_files():
                return jsonify({"ok": False, "error": "no intrinsics yet — run Solve K/D or Import intrinsics from manifest first"})
            K = np.load(self.paths.CAMERA_MATRIX)
            D = np.load(self.paths.DIST_COEFFS)
            warn = self._implausible_warning(K)
            if warn:
                return jsonify({"ok": False, "error": "These intrinsics are implausible; not written to manifest:\n" + warn})
            try:
                written = self.paths.write_manifest_intrinsics(K, D)
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"write failed: {e}"})
            self.hint = (f"Wrote camera_matrix / dist_coeffs (updated {', '.join(written)}); "
                         "restart start.sh to take effect.")
            print(self.hint, flush=True)
            return jsonify({"ok": True, "hint": self.hint, "written": written})

        @app.post(f"/{self.name}/reset")
        def _reset():
            # Does not claim hardware: only deletes captured images, touches no camera
            removed = 0
            for p in self.paths.INTRINSICS_IMAGES.glob("calib_*.png") if self.paths.INTRINSICS_IMAGES.exists() else []:
                p.unlink()
                removed += 1
            self.result = None
            print(f"Cleared {removed} calibration images", flush=True)
            return jsonify({"ok": True, "hint": f"Cleared {removed} images.", "count": 0})

    # ---------- summary ----------

    def _result_text(self) -> str:
        if not self.result:
            return ("Not solved yet.\n" if not self._has_files()
                    else "Intrinsics exist in artifacts (from a previous calibration or manifest import); not solved this session.")
        lines = [f"Overall reprojection error RMS: {self.result['rms']:.6f} px"]
        for warn in (self._implausible_warning(), self.result.get("warning")):
            if warn:
                lines += ["", warn]
        lines += ["", "K =", str(self.result["K"]),
                  "", "distortion coefficients [k1,k2,p1,p2,k3] =", str(self.result["D"]), "", "per-image error (px):"]
        lines += [f"  {name}: {err:.4f}" for name, err in self.result["per_view"]]
        return "\n".join(lines)

    def _implausible_warning(self, K: np.ndarray | None = None) -> str | None:
        """The solved focal length must be consistent with the image width.

        Low reprojection error does not mean correct parameters: with monotonous photos (board always facing the camera, little position/distance variation),
        focal length and distortion are unconstrained and the solver can fit the points tightly with absurd parameters. This check catches such solutions.
        """
        if K is None:
            if not self.result:
                return None
            K = np.array(self.result["K"])
        images = self._images()
        if not images:
            return None
        frame = cv2.imread(images[0])
        if frame is None:
            return None
        w = frame.shape[1]
        fx = float(K[0][0])
        lo, hi = 0.3 * w, 1.5 * w          # FOV roughly 37°~118°; common cameras fall in this range
        if lo <= fx <= hi:
            return None
        return (f"⚠️ These intrinsics are implausible: fx={fx:.0f}px, while a {w}px-wide frame normally uses "
                f"{lo:.0f}~{hi:.0f}px; low reprojection error can also occur in such solutions (model freedom forces points to fit). "
                "Likely the photos were too monotonous — reshoot with board tilt ±20~30°, placed near the corners and edges, varying distance, "
                "capture 15+ images, then solve.")

    def summary(self) -> dict:
        if self._has_files():
            K = np.load(self.paths.CAMERA_MATRIX)
            lines = [
                f"Intrinsics exist: fx={K[0, 0]:.2f} fy={K[1, 1]:.2f} cx={K[0, 2]:.2f} cy={K[1, 2]:.2f}",
                f"Captured images: {len(self._images())}",
                "Click Write to manifest to sync camera_matrix / dist_coeffs into both manifests",
            ]
            warn = self._implausible_warning(K)
            if warn:
                lines.append(warn)
            return {"ok": not warn, "lines": lines}
        return {"ok": False, "lines": ["Intrinsics not calibrated yet. Hand-eye calibration requires intrinsics first (image must be undistorted). "
                                       "If the manifest already has intrinsics, use Import intrinsics from manifest."]}
