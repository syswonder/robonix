# Description: measure_z — records the end-effector z when "the fingertip touches the table", i.e. desktop_height used by pick/place.
#
# Flow: move to start pose → drag the fingertip near the table with the free button (or enter xyz and click Move there for fine-tuning)
# → click Record current z when the fingertip touches the table → click Write to manifest to write the values into both manifests and tools/calibration/config.yaml.
#
# Difference from agilex s10/steps/measure_z.py: there you add a +2cm margin manually after recording;
# this deployment's desktop_height is exactly this fingertip-touches-table z (the O6 palm is longer, hence 0.125 → 0.14),
# so the recorded value is written as-is with no compensation.
import json
import time

from flask import jsonify, request

import paths
from common.ui import Step, stream_response
from utils.config_getter import get_config_value


class MeasureZStep(Step):
    name = "measure_z"
    title = "Measure Z"
    desc = ("measure_z always uses the six-finger 0.2 hand pose: set six fingers to 0.2 → move to start pose → hold "
            "the free button and drag the fingertip near the table (or enter xyz and click Move there for slow fine-tuning) → "
            "click Record current z when the fingertip just touches the table → click Write to manifest. The recorded value becomes desktop_height as-is, "
            "with no extra offset.")
    needs = ("camera", "arm")
    paths = paths
    # Hand pose for measure_z: uniform six-finger openness (closing needs clearance; 0.2 is the baseline where the fingertip reaches low enough)
    MEASURE_HAND = 0.2

    def __init__(self):
        super().__init__()
        self.pos = None
        self.recorded = None
        self.hint = "Set six fingers to 0.2, move to the start pose, and drag the fingertip to the table."
        self._load()

    # ---------- helpers ----------

    def _default_speed(self) -> float:
        return float(get_config_value("measure_z_linear_speed_mm_s", 10.0, raise_if_missing=False))

    def _max_speed(self) -> float:
        return float(get_config_value("linear_speed_mm_s", 100.0, raise_if_missing=False))

    def _load(self) -> None:
        if self.paths.HEIGHTS.exists():
            try:
                with open(self.paths.HEIGHTS, encoding="utf-8") as f:
                    self.recorded = json.load(f)
            except Exception:  # noqa: BLE001
                self.recorded = None

    def _frame(self):
        try:
            frame = self.rig.camera().get_frames()["color"]
        except Exception:  # noqa: BLE001
            return None
        return frame

    def _manifest_heights(self) -> dict:
        """Other height-related z values in the manifest (read-only display, never auto-edited)."""
        try:
            cfg, src = self.paths.read_manifest_jaka_config()
        except Exception as e:  # noqa: BLE001
            return {"error": str(e)}
        out = {"source": src}
        for key in ("grasp_pose", "hover_pose"):
            pose = cfg.get(key)
            if isinstance(pose, list) and len(pose) >= 3:
                out[key] = float(pose[2])
        if isinstance(cfg.get("desktop_height"), (int, float)):
            out["desktop_height"] = float(cfg["desktop_height"])
        return out

    # ---------- page ----------

    def _height_inputs(self) -> dict:
        """Initial values for the page's grasp/hover inputs: current manifest values.

        Never default to 0 — an empty or 0 input would let a casual Write to manifest put 0 into
        the manifest, sending the arm straight into the base. When the manifest is unreadable, use grasp 0.14 / hover 0.29
        as placeholders (values from this deployment's history) and note the source on the page.
        """
        try:
            cfg, src = self.paths.read_manifest_jaka_config()
        except Exception:  # noqa: BLE001
            cfg, src = {}, ""
        grasp = cfg.get("grasp_pose")
        hover = cfg.get("hover_pose")
        g = float(grasp[2]) if isinstance(grasp, list) and len(grasp) >= 3 else 0.14
        h = float(hover[2]) if isinstance(hover, list) and len(hover) >= 3 else 0.29
        return {"grasp": g, "hover": h, "source": src or "(manifest unreadable)"}

    def html(self) -> str:
        tool_z = float(get_config_value("default_desktop_height", 0.14, raise_if_missing=False))
        hand = self.MEASURE_HAND
        heights = self._height_inputs()
        return f"""
<div class="row">
  <div class="col"><img class="stream" src="/{self.name}/stream" alt="camera"></div>
  <div class="col">
    <div id="msg" class="status" style="display:none"></div>
    <div id="hint" class="status">{self.hint}</div>
    <div class="kv">Current TCP: <b id="pos">-</b> · dragging: <b id="drag">-</b> · e-stop: <b id="estop">-</b></div>
    <p class="kv">measure_z always uses six-finger openness <b>{hand}</b>; "Back to start pose" writes this hand pose automatically first.</p>
    <p>
      <button class="primary" onclick="act('pose')">Back to start pose</button>
      <button class="primary" onclick="act('record')">Record current z (fingertip touches table)</button>
    </p>
    <h2>Fine-tune to just touch the table</h2>
    <p>
      x <input id="x" type="number" step="0.005" style="width:6.5em">
      y <input id="y" type="number" step="0.005" style="width:6.5em">
      z <input id="z" type="number" step="0.005" style="width:6.5em">
    </p>
    <p>
      speed <input id="speed" type="number" step="1" min="1" max="{self._max_speed():.0f}"
                 value="{self._default_speed():.0f}" style="width:5.5em"> mm/s
      <button onclick="act('move')">Move there</button>
      <button onclick="fillCurrent()">Fill current arm TCP position</button>
    </p>
    <div class="kv">"Move there" keeps the current TCP orientation and only moves xyz at the speed above (default
      {self._default_speed():.0f} mm/s, max {self._max_speed():.0f}). The speed applies only to this move and
      restores the calibration config speed afterwards — use small values for millimetre fine-tuning near the table.</div>
    <p><button class="primary" onclick="act('write_manifest')">Write to manifest (desktop / grasp / hover)</button></p>
    <h2>Grasp and hover heights</h2>
    <p class="kv">The two z values used by grab, prefilled from the manifest ({heights["source"]}).
      grasp = <code>grasp_pose[2]</code>, hover = <code>hover_pose[2]</code> (only z changes; x/y/rpy untouched).</p>
    <p>
      grasp z <input id="grasp_z" type="number" step="0.001" min="0.001"
                    value="{heights["grasp"]!r}" style="width:7em"> m
      hover z <input id="hover_z" type="number" step="0.001" min="0.001"
                    value="{heights["hover"]!r}" style="width:7em"> m
      <button onclick="fillHeights()">Fill manifest values</button>
    </p>
    <h2>Recorded values</h2>
    <div class="mono" id="rec">-</div>
    <h2>Current manifest heights (for comparison)</h2>
    <div class="mono" id="heights">-</div>
  </div>
</div>
<script>
async function act(what) {{
  const num = (id) => {{ const v = document.getElementById(id).value.trim(); return v === "" ? null : +v; }};
  const body = JSON.stringify({{
    x: +document.getElementById("x").value, y: +document.getElementById("y").value,
    z: +document.getElementById("z").value,
    speed: +document.getElementById("speed").value,
    grasp_z: num("grasp_z"),
    hover_z: num("hover_z")}});
  const j = await (await fetch("/{self.name}/" + what,
      {{method: "POST", headers: {{"Content-Type": "application/json"}}, body}})).json();
  const el = document.getElementById("msg");
  el.style.display = "block";
  el.textContent = (j.hint || j.error || "") + (j.written ? " (updated: " + j.written.join(", ") + ")" : "");
  el.className = "status " + (j.ok ? "ok" : "err");
  tick();
}}
function fillCurrent() {{
  const p = document.getElementById("pos").textContent;
  const m = p.match(/\\[([-\\d.]+), ([-\\d.]+), ([-\\d.]+)\\]/);
  if (m) {{
    document.getElementById("x").value = m[1];
    document.getElementById("y").value = m[2];
    document.getElementById("z").value = m[3];
  }}
}}
function fillHeights(manifest) {{
  if (manifest) {{
    if (manifest.grasp_pose !== undefined) document.getElementById("grasp_z").value = manifest.grasp_pose.toFixed(6);
    if (manifest.hover_pose !== undefined) document.getElementById("hover_z").value = manifest.hover_pose.toFixed(6);
    return;
  }}
  fetch("/{self.name}/state").then(r => r.json()).then(s => {{ if (s.manifest) fillHeights(s.manifest); }});
}}
async function tick() {{
  try {{
    const s = await (await fetch("/{self.name}/state")).json();
    document.getElementById("pos").textContent = s.pos || "-";
    document.getElementById("drag").textContent = s.dragging === null ? "?" : (s.dragging ? "yes" : "no");
    document.getElementById("estop").textContent = s.estop === null ? "?" : (s.estop ? "pressed" : "ok");
    document.getElementById("rec").textContent = s.rec_text || "Not recorded yet.";
    document.getElementById("heights").textContent = s.heights || "-";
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
            # Read-only polling (same lesson as intrinsics: polling acquire re-takes an ended step).
            owner = self.rig.owner()
            if owner and owner != self.name:
                return jsonify({"ok": False, "hint": f"'{owner}' is using the camera/arm.",
                                "pos": self.pos, "dragging": None, "estop": None,
                                "recorded": self.recorded, "heights": self._heights_text(),
                                "manifest": self._manifest_heights()})
            dragging = estop = None
            try:
                arm = self.rig.arm()
                self.pos = [round(v, 4) for v in arm.end_pos()]
                st = arm.status()
                dragging, estop = st.get("dragging"), st.get("estop")
            except Exception as e:  # noqa: BLE001
                if "released via" in str(e):
                    return jsonify({"ok": False, "hint": str(e), "pos": self.pos,
                                    "dragging": None, "estop": None,
                                    "recorded": self.recorded, "heights": self._heights_text(),
                                "manifest": self._manifest_heights()})
                # Arm unreachable does not block record display; give a readable reason
                self.hint = f"failed to read arm: {e}"
            hint = self.hint
            ok = self.recorded is not None
            if dragging:
                hint = "Dragging: click Record current z when the fingertip touches the table."
                ok = True
            return jsonify({"ok": ok, "hint": hint,
                            "pos": "[%.4f, %.4f, %.4f]" % tuple(self.pos) if self.pos else None,
                            "dragging": dragging, "estop": estop,
                            "recorded": self.recorded, "rec_text": self._rec_text(),
                            "heights": self._heights_text(),
                            "manifest": self._manifest_heights()})


        @app.post(f"/{self.name}/pose")
        def _pose():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            try:
                arm = self.rig.arm()
                if arm.status().get("dragging"):
                    return jsonify({"ok": False, "error": "still dragging (free button not released)"})
                if not arm.take_over():
                    return jsonify({"ok": False, "error": "failed to take over the arm (e-stop?)"})
                # Fixed hand pose for measure_z: set six fingers = MEASURE_HAND before moving the arm so fingertip reach is reproducible
                if not arm.set_hand_joint_positions_normalized([self.MEASURE_HAND] * 6):
                    return jsonify({"ok": False, "error": "failed to write hand (hand link unavailable? is end_effector hand?)"})
                if not arm.start_pose():
                    return jsonify({"ok": False, "error": "failed to return to start pose automatically — move it manually with the free button"})
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"Arm move failed: {e}"})
            self.hint = ("Six fingers set to %.2f and moved to start pose. Hold the free button and drag the fingertip near the table."
                         % self.MEASURE_HAND)
            return jsonify({"ok": True, "hint": self.hint})

        @app.post(f"/{self.name}/move")
        def _move():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            data = request.get_json(silent=True) or {}
            try:
                target = [float(data["x"]), float(data["y"]), float(data["z"])]
            except (KeyError, TypeError, ValueError):
                return jsonify({"ok": False, "error": "fill all three of x/y/z (click Fill current arm TCP position first, then edit)"})
            try:
                speed = float(data.get("speed", self._default_speed()))
            except (TypeError, ValueError):
                return jsonify({"ok": False, "error": "speed must be a number (mm/s)"})
            if not 1.0 <= speed <= self._max_speed():
                return jsonify({"ok": False, "error": "speed must be in 1~%.0f mm/s" % self._max_speed()})
            try:
                arm = self.rig.arm()
                if arm.status().get("dragging"):
                    return jsonify({"ok": False, "error": "still dragging (free button not released)"})
                if not arm.take_over():
                    return jsonify({"ok": False, "error": "failed to take over the arm (e-stop?)"})
                if not arm.move_to_keep_orientation(target, slow_mm_s=speed):
                    return jsonify({"ok": False, "error": "move failed (no solution or not reached); try a smaller step"})
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"Arm move failed: {e}"})
            self.hint = ("Moved to [%.4f, %.4f, %.4f] at %.0f mm/s. Click Record current z when the fingertip touches the table."
                         % (target[0], target[1], target[2], speed))
            return jsonify({"ok": True, "hint": self.hint})

        @app.post(f"/{self.name}/record")
        def _record():
            err = self.acquire()
            if err:
                return jsonify({"ok": False, "error": err})
            data = request.get_json(silent=True) or {}
            try:
                pos = [float(v) for v in self.rig.arm().end_pos()]
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"failed to read end-effector pose: {e}"})
            # Fingertip-touches-table z is used directly as desktop_height; no offset (fixed 0.2 hand pose already includes closing clearance)
            record = {"desktop_z": pos[2], "hand": [self.MEASURE_HAND] * 6,
                      "pos": pos, "ts": time.strftime("%Y-%m-%d %H:%M:%S")}
            self.paths.ARTIFACTS.mkdir(parents=True, exist_ok=True)
            with open(self.paths.HEIGHTS, "w", encoding="utf-8") as f:
                json.dump(record, f, ensure_ascii=False, indent=2)
            self.recorded = record
            self.hint = ("Recorded desktop z = %.4f m (hand pose %.2f). Click Write to manifest to apply."
                         % (pos[2], self.MEASURE_HAND))
            print("Recorded desktop_z=%.4f (hand pose %.2f) -> %s"
                  % (pos[2], self.MEASURE_HAND, self.paths.HEIGHTS), flush=True)
            return jsonify({"ok": True, "hint": self.hint, "recorded": record,
                            "rec_text": self._rec_text()})

        @app.post(f"/{self.name}/write_manifest")
        def _write_manifest():
            if self.recorded is None:
                return jsonify({"ok": False, "error": "no recorded value yet — click Record current z first"})
            try:
                desktop_z = float(self.recorded["desktop_z"])
            except (KeyError, TypeError, ValueError):
                return jsonify({"ok": False, "error": "record has no usable desktop_z — record again"})
            data = request.get_json(silent=True) or {}
            # Clearing the field makes JS send null / empty string → treat as "not filled" and skip; never write 0 into
            # the manifest (hover/grasp 0 sends the arm straight into the base).
            heights: dict[str, float | None] = {}
            for key in ("grasp_z", "hover_z"):
                raw = data.get(key)
                if raw is None or raw == "":
                    heights[key] = None
                    continue
                try:
                    val = float(raw)
                except (TypeError, ValueError):
                    return jsonify({"ok": False, "error": f"{key} must be a number"})
                if not val > 0.0:
                    return jsonify({"ok": False, "error":
                                    f"{key} must be greater than 0 (0 sends the arm into the base); "
                                    "click Fill manifest values to restore anything you do not want to change"})
                if val > 2.0:
                    return jsonify({"ok": False, "error": f"{key} is out of a sane range (0~2 m)"})
                heights[key] = val
            try:
                written = self.paths.write_desktop_height(
                    desktop_z, tool_z=desktop_z,
                    grasp_z=heights["grasp_z"], hover_z=heights["hover_z"])
            except Exception as e:  # noqa: BLE001
                return jsonify({"ok": False, "error": f"write failed: {e}"})
            parts = [f"desktop_height = {desktop_z:.4f}"]
            if heights["grasp_z"] is not None:
                parts.append(f"grasp_pose z = {heights['grasp_z']:.4f}")
            if heights["hover_z"] is not None:
                parts.append(f"hover_pose z = {heights['hover_z']:.4f}")
            self.hint = ("Wrote %s (updated %s); restart start.sh to take effect."
                         % (", ".join(parts), ", ".join(written)))
            print(self.hint, flush=True)
            return jsonify({"ok": True, "hint": self.hint, "written": written})

    # ---------- summary ----------

    def _rec_text(self) -> str:
        rec = self.recorded
        if not rec:
            return "Not recorded yet."
        pos = rec.get("pos") or []
        text = f"desktop z = {rec['desktop_z']:.4f} m ({rec.get('ts', '')})"
        hand = rec.get("hand")
        if hand:
            text += "\nhand pose at measure_z = [" + ", ".join("%.2f" % v for v in hand) + "]"
        if pos:
            text += "\nTCP at record = [" + ", ".join("%.4f" % v for v in pos) + "]"
        return text

    def _heights_text(self) -> str:
        heights = self._manifest_heights()
        if "error" in heights:
            return "failed to read manifest: " + heights["error"]
        rec = self.recorded or {}
        desktop_z = rec.get("desktop_z")
        lines = [f"Manifest source: {heights.pop('source')}"]

        rows = [
            ("desktop_height", "desktop_height", desktop_z),
            ("grasp_pose[2] grasp", "grasp_pose", None),
            ("hover_pose[2] hover", "hover_pose", None),
        ]
        for label, key, want in rows:
            if key not in heights:
                continue
            z = heights[key]
            if want is None:
                flag = " (not changed by measure_z)" if key != "desktop_height" else ""
            else:
                flag = "✓" if abs(z - want) < 1e-6 else f" (expected {want:.4f})"
            lines.append(f"{label:<22} {z:.4f}{flag}")
        if not rec:
            lines.append("(record once to compare with the recorded value)")
        return "\n".join(lines)

    def summary(self) -> dict:
        if not self.recorded:
            return {"ok": False, "lines": ["Desktop height not measured yet (fingertip-touches-table z at six-finger 0.2 pose)."]}
        rec = self.recorded
        try:
            cfg, src = self.paths.read_manifest_jaka_config()
            cur = cfg.get("desktop_height")
            ok = isinstance(cur, (int, float)) and abs(cur - rec["desktop_z"]) < 1e-6
            lines = [
                f"desktop z = {rec['desktop_z']:.4f} m (hand pose {self.MEASURE_HAND})",
                f"manifest desktop_height = {cur} ({src}): {'matches' if ok else 'mismatch, needs writing'}",
            ]
            return {"ok": ok, "lines": lines}
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "lines": [f"record: desktop {rec['desktop_z']:.4f} m", f"failed to read manifest: {e}"]}
