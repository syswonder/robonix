# Description: hand-eye calibration (2D homography) — shared implementation, artifact paths bound by the deployment (station/steps/handeye.py).
#
# The image **must already be undistorted with intrinsics** (runtime also undistorts before detection): without intrinsics, do intrinsics first;
# this step refuses to start, avoiding a matrix inconsistent with runtime.
# Flow: click a point on the image → drag the gripper tip to align → record (read end-effector xy) → back to start pose → fit once enough points.
import threading

import cv2
import numpy as np
from flask import jsonify, request

from common.homography import (calibrate_2d_from_correspondences,
                               compute_reprojection_errors, format_report)
from common.ui import Step, stream_response


class HandeyeStep(Step):
    name = "handeye"
    title = "Hand-eye"
    desc = ("Click a visible point on the table in the image → hold the end-effector free button and drag the gripper tip to it → "
            "click Record → release the free button → click Back to start pose. After ≥4 points "
            "(9~16 spread out recommended), click Fit homography. The image is already undistorted with intrinsics.")
    needs = ("camera", "arm")
    # Bound by subclass: this deployment's paths module (HANDEYE_* / HOMOGRAPHY / CAMERA_MATRIX)
    paths = None

    def __init__(self):
        super().__init__()
        self.selected = None
        self.image_points: list = []
        self.robot_points: list = []
        self.report = None
        self.hint = "First click a point on the image."
        self._lock = threading.Lock()
        self._load_points()

    # ---------- storage ----------

    def _load_points(self) -> None:
        if self.paths.HANDEYE_IMAGE_POINTS.exists() and self.paths.HANDEYE_ROBOT_POINTS.exists():
            try:
                self.image_points = list(np.load(self.paths.HANDEYE_IMAGE_POINTS))
                self.robot_points = list(np.load(self.paths.HANDEYE_ROBOT_POINTS))
                if len(self.image_points) == len(self.robot_points) and self.image_points:
                    print("Restored %d points from disk" % len(self.image_points), flush=True)
                    self.hint = "Restored %d points from disk; continue collecting." % len(self.image_points)
                else:
                    self.image_points, self.robot_points = [], []
            except Exception as e:  # noqa: BLE001
                print("failed to restore points:", e, flush=True)
                self.image_points, self.robot_points = [], []

    def _save_points(self) -> None:
        self.paths.HANDEYE_DIR.mkdir(parents=True, exist_ok=True)
        np.save(self.paths.HANDEYE_IMAGE_POINTS, np.array(self.image_points, dtype=np.float32))
        np.save(self.paths.HANDEYE_ROBOT_POINTS, np.array(self.robot_points, dtype=np.float32))

    def guard(self) -> str | None:
        """No intrinsics, no entry: the hand-eye image must be undistorted first, otherwise the matrix disagrees with runtime."""
        return self._require_intrinsics()

    def _require_intrinsics(self) -> str | None:
        if self.rig.has_intrinsics():
            return None
        return ("No camera intrinsics yet; this step cannot start — calibration images must be undistorted, "
                "matching runtime. Calibrate once on the Intrinsics page, or click "
                "Import intrinsics from manifest if the manifest already has intrinsics.")

    def _frame(self):
        """Fetch a frame and draw the selected point (red) and recorded points (green).

        Returns None when the camera is unavailable (released/not owned/open failed) — throwing in the MJPEG generator drops the stream.
        """
        try:
            frame = self.rig.camera().get_frames()["color"]
        except Exception:  # noqa: BLE001
            return None
        if frame is None:
            return None
        if self.selected is not None:
            cv2.circle(frame, tuple(self.selected), 8, (0, 0, 255), -1)
        for (ix, iy) in self.image_points:
            cv2.circle(frame, (int(ix), int(iy)), 6, (0, 255, 0), -1)
        return frame

    def _move_to_start_pose(self) -> str | None:
        """Return to the start/observation pose; returns a message on failure."""
        try:
            arm = self.rig.arm()
            if arm.status().get("dragging"):
                return "Still dragging (free button not released) — release the button then click this"
            if not arm.take_over():
                return "Failed to take over the arm (e-stop?)"
            if not arm.start_pose():
                return "Failed to return to start pose automatically (Cartesian no solution?) — drag the arm back to the observation pose with the free button"
        except Exception as e:  # noqa: BLE001
            return f"Arm move failed: {e}"
        return None

    # ---------- page ----------

    def html(self) -> str:
        return f"""
<div class="row">
  <div class="col"><img class="stream" src="/{self.name}/stream" alt="camera"></div>
  <div class="col">
    <div id="hint" class="status">{self.hint}</div>
    <div class="kv">Pairs collected: <b id="pairs">0</b> · intrinsics: <b id="intr">-</b></div>
    <p>
      <button class="primary" onclick="act('record')">Record (selected point + arm end-effector xy)</button>
      <button onclick="act('pose')">Back to start pose</button>
    </p>
    <p>
      <button class="primary" onclick="act('finish')">Fit homography</button>
      <button class="danger" onclick="if(confirm('Clear all collected points (including on disk)?')) act('reset')">Clear points</button>
    </p>
    <h2>Fit result</h2>
    <div class="mono" id="report">{self.report or "-"}</div>
  </div>
</div>
<script>
const img = document.querySelector("img.stream");
img.addEventListener("click", (e) => {{
  const rect = img.getBoundingClientRect();
  const x = Math.round((e.clientX - rect.left) * img.naturalWidth / rect.width);
  const y = Math.round((e.clientY - rect.top) * img.naturalHeight / rect.height);
  fetch("/{self.name}/click", {{method: "POST", headers: {{"Content-Type": "application/json"}},
                                body: JSON.stringify({{x, y}})}}).then(tick);
}});
async function act(what) {{
  const j = await (await fetch("/{self.name}/" + what, {{method: "POST"}})).json();
  const el = document.getElementById("hint");
  el.textContent = j.hint || j.error || "";
  el.className = "status " + (j.ok ? "ok" : "err");
  tick();
}}
async function tick() {{
  try {{
    const s = await (await fetch("/{self.name}/state")).json();
    document.getElementById("pairs").textContent = s.pairs;
    document.getElementById("intr").textContent = s.has_intrinsics ? "calibrated" : "not calibrated (go to intrinsics page)";
    document.getElementById("report").textContent = s.report || "-";
  }} catch (e) {{}}
}}
setInterval(tick, 900); tick();
</script>"""

    # ---------- actions ----------

    def register(self) -> None:
        app = self.app

        @app.get(f"/{self.name}/stream")
        def _stream():
            return stream_response(lambda: self._frame())

        @app.get(f"/{self.name}/state")
        def _state():
            with self._lock:
                pairs = len(self.image_points)
            return jsonify({"pairs": pairs, "report": self.report,
                            "has_intrinsics": self.rig.has_intrinsics(),
                            "owner": self.rig.owner()})

        @app.post(f"/{self.name}/click")
        def _click():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            data = request.get_json(silent=True) or {}
            with self._lock:
                self.selected = (int(data.get("x", 0)), int(data.get("y", 0)))
            self.hint = ("Selected %s. Hold the end-effector free button and drag the gripper tip to that point, then click Record."
                         % (self.selected,))
            return jsonify({"ok": True, "hint": self.hint})

        @app.post(f"/{self.name}/record")
        def _record():
            err = self.acquire() or self._require_intrinsics()
            if err:
                return jsonify({"ok": False, "error": err})
            with self._lock:
                sel = self.selected
            if sel is None:
                return jsonify({"ok": False, "error": "click a point on the image first"})
            try:
                pos = self.rig.arm().end_pos()
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"failed to read end-effector pose: {e}"})
            with self._lock:
                self.robot_points.append(np.array(pos[:2], dtype=np.float32))
                self.image_points.append(np.array(sel, dtype=np.float32))
                self.selected = None
                self._save_points()
                n = len(self.image_points)
            self.hint = "Recorded #%d. Release the free button, click Back to start pose, then do the next point." % n
            print("Recorded #%d image point%s -> end-effector xy(%.4f, %.4f)" % (n, sel, pos[0], pos[1]), flush=True)
            return jsonify({"ok": True, "hint": self.hint, "pairs": n})

        @app.post(f"/{self.name}/pose")
        def _pose():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            err = self._move_to_start_pose()
            if err:
                return jsonify({"ok": False, "error": err})
            self.hint = "Back at the start pose; click the next point."
            return jsonify({"ok": True, "hint": self.hint})

        @app.post(f"/{self.name}/finish")
        def _finish():
            err = self.acquire() or self._require_intrinsics()
            if err:
                return jsonify({"ok": False, "error": err})
            with self._lock:
                image_points = np.array(self.image_points, dtype=np.float32)
                robot_points = np.array(self.robot_points, dtype=np.float32)
            if len(image_points) < 4:
                return jsonify({"ok": False, "error": f"not enough calibration points ({len(image_points)} < 4)"})
            try:
                homography, inlier = calibrate_2d_from_correspondences(image_points, robot_points)
                self.paths.HANDEYE_DIR.mkdir(parents=True, exist_ok=True)
                np.save(self.paths.HOMOGRAPHY, homography)
                np.save(self.paths.HANDEYE_IMAGE_POINTS, image_points)
                np.save(self.paths.HANDEYE_ROBOT_POINTS, robot_points)
                errors = compute_reprojection_errors(homography, image_points, robot_points)
                report = format_report(homography, image_points, robot_points, inlier)
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"fit failed: {e}"})
            (self.paths.HANDEYE_DIR / "2d_homography_report.txt").write_text(report, encoding="utf-8")
            with self._lock:
                self.report = report
            print(report, flush=True)
            print("Saved: %s" % self.paths.HOMOGRAPHY, flush=True)
            self.hint = ("Done: mean error %.1f mm / max %.1f mm (%d points). Copy the YAML block below into "
                         "homography_matrix in both manifests (robonix_manifest.yaml and .local.yaml)."
                         % (errors.mean() * 1000, errors.max() * 1000, len(image_points)))
            return jsonify({"ok": True, "hint": self.hint, "report": report})

        @app.post(f"/{self.name}/reset")
        def _reset():
            # Does not claim hardware: just deletes files and clears memory, touches no camera or arm.
            with self._lock:
                self.image_points, self.robot_points, self.selected, self.report = [], [], None, None
            for p in (self.paths.HANDEYE_IMAGE_POINTS, self.paths.HANDEYE_ROBOT_POINTS,
                      self.paths.HOMOGRAPHY):
                if p.exists():
                    p.unlink()
            self.hint = "Cleared; ready to collect again."
            return jsonify({"ok": True, "hint": self.hint})

    # ---------- summary ----------

    def summary(self) -> dict:
        lines = []
        ok = self.paths.HOMOGRAPHY.exists()
        if ok:
            H = np.load(self.paths.HOMOGRAPHY)
            lines.append("Homography exists (artifacts/2d_homography.npy)")
            lines.append("To copy into manifest: " + str(np.round(H, 8).tolist()))
        else:
            lines.append("No homography yet.")
        with self._lock:
            if self.image_points:
                lines.append(f"Currently {len(self.image_points)} points collected")
        return {"ok": ok, "lines": lines}
