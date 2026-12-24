# Description: verify — click a point on the image, let the arm move the gripper tip there, and eyeball whether it is right.
#
# Calibration itself only verifies 'the points match' (reprojection error); this step runs the real arm once: pixel → homography → arm plane
# (x, y) → move to (x, y, z). Does not go through the robonix stack (primitives are for runtime; not needed during calibration).
# Difference from the agilex version: JAKA uses controller-side IK (JakaDriver.move_pose linear + IK fallback),
# no SLSQP/URDF local IK needed.
import json
import threading
import time

import cv2
import numpy as np
from flask import jsonify, request

import paths
from common.homography import image_to_robot_xy
from common.ui import Step, stream_response


class VerifyStep(Step):
    name = "verify"
    title = "Verify"
    desc = ("Click a point on the image → the arm moves the gripper tip there (pixel mapped via homography to arm coordinates). "
            "Eyeball whether the gripper tip lands exactly on that object. Moves the arm.")
    needs = ("camera", "arm")
    paths = paths

    def __init__(self):
        super().__init__()
        self.selected = None
        self.last = None          # latest "move there" display string (restored from VERIFY_LAST)
        self.hint = "Click a point on the image first, then click Move there."
        self._lock = threading.Lock()
        self._load_last()

    # ---------- verify records ----------

    def _load_last(self) -> None:
        rec = self._last_record()
        if rec:
            self.last = self._format_record(rec)

    def _last_record(self) -> dict | None:
        """Last verify record; returns None when the file is missing/corrupt."""
        try:
            with open(self.paths.VERIFY_LAST, encoding="utf-8") as f:
                rec = json.load(f)
            float(rec["pixel"][0]), float(rec["xyz"][0])
            return rec
        except (OSError, ValueError, KeyError, TypeError, IndexError):
            return None

    @staticmethod
    def _format_record(rec: dict) -> str:
        px = rec["pixel"]
        xyz = rec["xyz"]
        return (f"pixel ({px[0]:.0f}, {px[1]:.0f}) → arm ({xyz[0]:.4f}, {xyz[1]:.4f}, "
                f"{xyz[2]:.4f}), moved there; check whether the gripper tip matches ({rec.get('ts', '')})")

    def _save_record(self, sel, xyz) -> dict:
        rec = {"pixel": [float(sel[0]), float(sel[1])],
               "xyz": [float(v) for v in xyz],
               "ts": time.strftime("%Y-%m-%d %H:%M:%S")}
        self.paths.ARTIFACTS.mkdir(parents=True, exist_ok=True)
        with open(self.paths.VERIFY_LAST, "w", encoding="utf-8") as f:
            json.dump(rec, f, ensure_ascii=False, indent=2)
        return rec

    def _homography_mtime(self) -> float | None:
        try:
            return self.paths.HOMOGRAPHY.stat().st_mtime
        except OSError:
            return None

    def _measured_record(self) -> dict | None:
        """measure_z record (with usable desktop_z); returns None when missing/corrupt."""
        try:
            with open(self.paths.HEIGHTS, encoding="utf-8") as f:
                rec = json.load(f)
            float(rec["desktop_z"])
            return rec
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def _measured_z(self) -> float | None:
        """Desktop z recorded by the measure_z page (fingertip touches table at six-finger 0.2 pose); None if invalid."""
        rec = self._measured_record()
        if rec is None:
            return None
        try:
            return float(rec["desktop_z"])
        except (TypeError, ValueError):
            return None

    def guard(self) -> str | None:
        """Verify moves the arm to (x, y, z): missing any of intrinsics, homography, or measure_z blocks entry.

        The measure_z record must **yield a readable z**, not merely exist — a corrupt record would silently
        fall back to the config default and the arm would descend at the wrong height and crash.
        """
        missing = [name for name, p in (("intrinsics", self.paths.CAMERA_MATRIX),
                                        ("homography", self.paths.HOMOGRAPHY),
                                        ("measure_z", self.paths.HEIGHTS)) if not p.exists()]
        if missing:
            return "missing " + ", ".join(missing) + "; finish earlier steps first (verify z comes from the measure_z record)."
        if self._measured_z() is None:
            return ("measure_z record yields no desktop height (artifacts/heights.json corrupt or incomplete) — "
                    "re-record on the measure_z page before verify can move the arm.")
        return None

    # ---------- helpers ----------

    def _frame(self):
        """Returns None when the camera is unavailable (throwing in the MJPEG generator drops the stream)."""
        try:
            frame = self.rig.camera().get_frames()["color"]
        except Exception:  # noqa: BLE001
            return None
        if frame is None:
            return None
        if self.selected is not None:
            cv2.circle(frame, tuple(self.selected), 8, (0, 0, 255), -1)
        return frame

    def _default_z(self) -> float:
        # guard() already ensures the record is valid; do not "fall back to the config default" — that would
        # let the arm descend at an uncalibrated height (crash risk).
        measured = self._measured_z()
        if measured is None:
            raise RuntimeError("measure_z record invalid; refusing to move the arm with a default z")
        return measured

    # ---------- page ----------

    def html(self) -> str:
        default_z = self._default_z()
        return f"""
<div class="row">
  <div class="col"><img class="stream" src="/{self.name}/stream" alt="camera"></div>
  <div class="col">
    <!-- Two separate blocks: msg=button action result (stays until the next action), hint=polled status -->
    <div id="msg" class="status" style="display:none"></div>
    <div id="hint" class="status">{self.hint}</div>
    <div class="kv">Selected point: <b id="sel">-</b> · mapped arm coordinates: <b id="xy">-</b> ·
      intrinsics: <b id="intr">-</b></div>
    <p>
      target z (arm base frame, metres) <input id="z" type="number" step="0.005" value="{default_z}" style="width:7em">
      <button class="primary" onclick="act('move')">Move there</button>
      <button onclick="act('pose')">Back to start pose</button>
    </p>
    <div class="kv">What it does: pixel → homography → arm plane (x, y) → end effector to (x, y, z), pointing straight down.
      The arm moves; confirm nobody is nearby before clicking.</div>
    <h2>Latest</h2>
    <div class="mono" id="last">-</div>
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
  const body = JSON.stringify({{z: +document.getElementById("z").value}});
  const j = await (await fetch("/{self.name}/" + what,
      {{method: "POST", headers: {{"Content-Type": "application/json"}}, body}})).json();
  const el = document.getElementById("msg");
  el.style.display = "block";
  el.textContent = j.hint || j.error || "";
  el.className = "status " + (j.ok ? "ok" : "err");
  tick();
}}
async function tick() {{
  try {{
    const s = await (await fetch("/{self.name}/state")).json();
    document.getElementById("sel").textContent = s.selected ? s.selected.join(", ") : "-";
    document.getElementById("xy").textContent = s.xy ? s.xy.map(v => v.toFixed(4)).join(", ") : "-";
    document.getElementById("intr").textContent = s.has_intrinsics ? "calibrated" : "not calibrated (go to intrinsics page)";
    document.getElementById("last").textContent = s.last || "-";
    if (s.hint) {{
      const el = document.getElementById("hint");
      el.textContent = s.hint;
      el.className = "status " + (s.ok ? "ok" : "err");
    }}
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
            xy = None
            if self.selected is not None and self.paths.HOMOGRAPHY.exists():
                xy = [float(v) for v in image_to_robot_xy(
                    np.load(self.paths.HOMOGRAPHY), self.selected)]
            return jsonify({"selected": list(self.selected) if self.selected else None, "xy": xy,
                            "has_intrinsics": self.rig.has_intrinsics(),
                            "last": self.last, "hint": self.hint,
                            "ok": self.last is not None})

        @app.post(f"/{self.name}/click")
        def _click():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            data = request.get_json(silent=True) or {}
            with self._lock:
                self.selected = (int(data.get("x", 0)), int(data.get("y", 0)))
            self.hint = "Selected %s; click Move there to send the arm tip." % (self.selected,)
            return jsonify({"ok": True, "hint": self.hint})

        @app.post(f"/{self.name}/move")
        def _move():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            missing = [name for name, p in (("intrinsics", self.paths.CAMERA_MATRIX),
                                            ("homography", self.paths.HOMOGRAPHY)) if not p.exists()]
            if missing:
                return jsonify({"ok": False, "error": "still missing: " + ", ".join(missing)})
            with self._lock:
                sel = self.selected
            if sel is None:
                return jsonify({"ok": False, "error": "click a point on the image first"})
            z = float((request.get_json(silent=True) or {}).get("z", self._default_z()))
            x, y = [float(v) for v in image_to_robot_xy(np.load(self.paths.HOMOGRAPHY), sel)]
            try:
                arm = self.rig.arm()
                if not arm.take_over():
                    return jsonify({"ok": False, "error": "failed to take over the arm (e-stop?)"})
                ok = arm.move_to([x, y, z], gripper_open_0to1=1)
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"Arm move failed: {e}"})
            if not ok:
                self.hint = "Move there failed (no solution or not reached); try another point or adjust z."
                return jsonify({"ok": False, "error": self.hint})
            self.last = self._format_record(self._save_record(sel, [x, y, z]))
            self.hint = self.last
            print(self.last, flush=True)
            return jsonify({"ok": True, "hint": self.hint})

        @app.post(f"/{self.name}/pose")
        def _pose():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            try:
                arm = self.rig.arm()
                if not arm.take_over():
                    return jsonify({"ok": False, "error": "failed to take over the arm (e-stop?)"})
                if not arm.start_pose():
                    return jsonify({"ok": False, "error": "failed to return to start pose automatically — drag back to the observation pose with the free button"})
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"failed to return to start pose: {e}"})
            self.hint = "Back at the start pose."
            return jsonify({"ok": True, "hint": self.hint})

    # ---------- summary ----------

    def summary(self) -> dict:
        """Home card.

        ok means "verified", not merely "preconditions met": there must be a successful "move there"
        record newer than the current homography — re-calibrating hand-eye invalidates old verification.
        """
        rec = self._last_record()
        h_mtime = self._homography_mtime()
        try:
            rec_ts = time.mktime(time.strptime(rec["ts"], "%Y-%m-%d %H:%M:%S")) if rec else None
        except (KeyError, TypeError, ValueError):
            rec_ts = None
        stale = rec_ts is not None and h_mtime is not None and rec_ts < h_mtime
        ok = rec is not None and not stale
        lines = ["After calibrating, click a point on the table, let the arm tip go there, and eyeball whether it is right."]
        if rec is None:
            lines.append("Not verified yet.")
        elif stale:
            lines.append(f"Last verify {rec['ts']} is older than the current homography ({time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(h_mtime))})"
                         " — verify again after recalibrating.")
        else:
            lines.append(self._format_record(rec))
        return {"ok": ok, "lines": lines}
