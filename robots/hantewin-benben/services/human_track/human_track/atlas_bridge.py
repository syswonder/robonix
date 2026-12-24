#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""human_track_rbnx — atlas bridge (Driver lifecycle).

Angular-only human-follow service (open loop: error -> cmd_vel directly):
  1. Discover the realsense_camera RGB topic (robonix/primitive/camera/rgb) and
     the chassis twist_in topic (robonix/primitive/chassis/twist_in, default
     /cmd_vel) via Atlas.
  2. Launch the standalone C++ process rbnx-build/bin/human_track_node: it
     subscribes to the RGB topic directly, runs TensorRT FP16 YOLO11 person
     inference, does single-target tracking + open-loop proportional turn
     control, and publishes geometry_msgs/Twist (angular.z only, linear always
     0) to the relay topic /track_cmd_vel.
  3. This Python process handles only lifecycle and robonix interaction:
     subscribes to /track_cmd_vel and forwards it to the real chassis cmd_vel;
     controls the C++ process enable/disable and receives status via
     stdin/stdout JSON.

Exposed externally:
  robonix/service/human_track/driver  lifecycle (gRPC Driver(CMD_INIT/SHUTDOWN))
  robonix/service/human_track/track   enable/disable/status (gRPC + MCP)

Config is delivered via Driver(CMD_INIT, config_json); see config.spec.
"""
from __future__ import annotations

import json
import logging
import os
import subprocess
import threading
import time
from pathlib import Path

from robonix_api import Service, Ok, Err, Deferred, ATLAS
from robonix_api.ros import RosBackend

logging.basicConfig(level=os.environ.get("HUMAN_TRACK_LOG_LEVEL", "INFO").upper(),
                    format="%(asctime)s [human_track] %(message)s")
log = logging.getLogger("human_track")

CAP_ID = os.environ.get("ROBONIX_CAPABILITY_ID", "human_track")
NAMESPACE = "robonix/service/human_track"

DEFAULT_ENGINE = "weights/yolo11n.fp16.engine"
DEFAULT_TRACK_CMD_VEL_TOPIC = "/track_cmd_vel"
NODE_BIN_REL = Path("rbnx-build") / "bin" / "human_track_node"

# Generated contract bindings (proto + MCP types). robonix_api adds this
# package's rbnx-build/codegen to sys.path on import, so direct imports work.
import human_track_pb2  # noqa: E402
import robonix_contracts_pb2_grpc as contracts_grpc  # noqa: E402
from human_track_mcp import (  # noqa: E402
    Track_Request as McpTrackRequest,
    Track_Response as McpTrackResponse,
)

track = Service(id=CAP_ID, namespace=NAMESPACE)

# ── ROS2 message types (lazy-loaded after init so /opt/ros is sourced) ──
_Image = None
_Twist = None


def _import_ros2() -> None:
    global _Image, _Twist
    from sensor_msgs.msg import Image as _RosImage  # type: ignore
    from geometry_msgs.msg import Twist as _RosTwist  # type: ignore
    _Image = _RosImage
    _Twist = _RosTwist


def _resolve_path(p: str, base: Path) -> str:
    """Return absolute paths as-is; resolve relative paths against base (package root)."""
    p = str(p)
    return p if os.path.isabs(p) else str(base / p)


def _as_bool(v, default: bool = False) -> bool:
    if v is None:
        return default
    if isinstance(v, bool):
        return v
    s = str(v).strip().lower()
    if s in ("1", "true", "yes", "on"):
        return True
    if s in ("0", "false", "no", "off"):
        return False
    return bool(v)


# ── Atlas dependency discovery ──────────────────────────────────────────────
def _resolve_endpoint(contract_id: str, provider_id: str = "") -> str | None:
    """Ask atlas which ROS2 topic backs `contract_id`; return it or None.

    Uses the same find_capability + connect_capability path as the
    navigation/map services: connect records this service as a consumer, and
    the Channel is closed immediately after getting the topic string.
    """
    try:
        recs = ATLAS.find_capability(contract_id=contract_id, transport="ros2",
                                     provider_id=provider_id)
    except Exception as e:  # noqa: BLE001
        log.debug("find_capability %s failed: %s", contract_id, e)
        return None
    if not recs:
        return None
    rec = recs[0]
    try:
        ch = track.connect_capability(rec, contract_id=contract_id, transport="ros2")
    except Exception as e:  # noqa: BLE001
        log.warning("connect %s/%s failed: %s", rec.provider_id, contract_id, e)
        return None
    endpoint = (ch.endpoint or "").strip()
    ch.close()
    return endpoint or None


# ── Shared state ──
_state_lock = threading.Lock()
_initialized = False
_enabled = False
_worker_alive = False

_cmd_vel_pub = None
_track_sub = None

_proc: subprocess.Popen | None = None
_proc_lock = threading.Lock()
_stdin_lock = threading.Lock()
_stdout_thread: threading.Thread | None = None
_stderr_thread: threading.Thread | None = None
_monitor_thread: threading.Thread | None = None
_perf_thread: threading.Thread | None = None
_stop_event = threading.Event()

_latest = {
    "has_target": False,
    "center_x": 0.0,
    "width": 0,
    "angular_z": 0.0,
}

# ── Rate stats (diagnostics): error computation = C++ status line rate; cmd_vel updates = /track_cmd_vel rate ──
_perf_lock = threading.Lock()
_perf = {
    "status_n": 0, "status_t0": time.monotonic(), "detect_ms_sum": 0.0,
    "cmd_n": 0, "cmd_t0": time.monotonic(),
}


def _perf_logger() -> None:
    """Log once every 1s: error computation Hz, cmd_vel update Hz, detect time, target center / has_target."""
    while not _stop_event.wait(1.0):
        with _perf_lock:
            sn = _perf["status_n"]; st = _perf["status_t0"]
            cn = _perf["cmd_n"]; ct = _perf["cmd_t0"]
            dsum = _perf["detect_ms_sum"]
            _perf["status_n"] = 0; _perf["status_t0"] = time.monotonic()
            _perf["cmd_n"] = 0; _perf["cmd_t0"] = time.monotonic()
            _perf["detect_ms_sum"] = 0.0
        with _state_lock:
            cx = _latest["center_x"]
            ht = _latest["has_target"]
        now = time.monotonic()
        status_hz = sn / (now - st) if now > st else 0.0
        cmd_hz = cn / (now - ct) if now > ct else 0.0
        avg_detect = (dsum / sn) if sn else 0.0
        log.info("perf: error_hz=%.1f cmd_hz=%.1f detect_ms=%.1f center_x=%.0f has_target=%s",
                 status_hz, cmd_hz, avg_detect, cx, "T" if ht else "F")


# ── track_cmd_vel -> real cmd_vel forwarding ─────────────────────────────────
def _publish_real(angular_z: float) -> None:
    if _cmd_vel_pub is None or _Twist is None:
        return
    twist = _Twist()  # linear and angular.x/y default to 0 (turn only)
    twist.angular.z = float(angular_z)
    _cmd_vel_pub.publish(twist)


def _on_track_cmd_vel(msg) -> None:
    """C++ process publishes to relay topic /track_cmd_vel; forward to real chassis cmd_vel."""
    with _state_lock:
        ok = _initialized and _enabled and _worker_alive
    wz = float(msg.angular.z) if ok else 0.0
    _publish_real(wz)
    with _state_lock:
        _latest["angular_z"] = wz
    with _perf_lock:
        _perf["cmd_n"] += 1


def _set_latest(**kwargs) -> None:
    with _state_lock:
        _latest.update(kwargs)


# ── C++ subprocess stdin/stdout JSON interaction ────────────────────────────
def _apply_status(obj: dict) -> None:
    try:
        detect_ms = float(obj.get("detect_ms", 0.0))
        cx = float(obj.get("center_x", 0.0))
        width = int(obj.get("width", 0))
        wz = float(obj.get("angular_z", 0.0))
        ht = bool(obj.get("has_target", False))
        with _state_lock:
            _latest["has_target"] = ht
            _latest["center_x"] = cx
            _latest["width"] = width
            _latest["angular_z"] = wz
        with _perf_lock:
            _perf["status_n"] += 1
            _perf["detect_ms_sum"] += detect_ms
        # Per-frame log: coordinate, normalized error, sent cmd angular velocity
        err = (cx - width / 2.0) / (width / 2.0) if width > 0 else 0.0
        log.info("frame: center_x=%.1f error=%+.3f cmd_wz=%+.3f has_target=%s",
                 cx, err, wz, "T" if ht else "F")
    except Exception as e:  # noqa: BLE001
        log.debug("bad status json %r: %s", obj, e)


def _send_command(cmd: str) -> bool:
    with _stdin_lock:
        with _proc_lock:
            p = _proc
        if p is None or p.poll() is not None or p.stdin is None:
            return False
        try:
            p.stdin.write(json.dumps({"cmd": cmd}) + "\n")
            p.stdin.flush()
            return True
        except Exception as e:  # noqa: BLE001
            log.warning("send command %s to human_track_node failed: %s", cmd, e)
            return False


def _stdout_reader(proc: subprocess.Popen) -> None:
    try:
        for line in proc.stdout:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                log.debug("human_track_node stdout: %s", line)
                continue
            if isinstance(obj, dict) and obj.get("type") == "status":
                _apply_status(obj)
    except Exception as e:  # noqa: BLE001
        log.debug("human_track_node stdout reader stopped: %s", e)


def _stderr_reader(proc: subprocess.Popen) -> None:
    try:
        for line in proc.stderr:
            line = line.rstrip()
            if line:
                log.info("node: %s", line)
    except Exception as e:  # noqa: BLE001
        log.debug("human_track_node stderr reader stopped: %s", e)


def _fail_safe_stop(reason: str) -> None:
    global _worker_alive
    with _state_lock:
        _worker_alive = False
        _latest["has_target"] = False
        _latest["angular_z"] = 0.0
    log.error("%s", reason)
    _publish_real(0.0)


def _proc_monitor(proc: subprocess.Popen) -> None:
    while not _stop_event.wait(0.2):
        rc = proc.poll()
        if rc is not None:
            with _state_lock:
                was_initialized = _initialized
            if was_initialized:
                _fail_safe_stop(
                    f"human_track_node exited unexpectedly (code={rc}); published zero Twist"
                )
            return


# ── track capability implementation ─────────────────────────────────────────
def _status_dict() -> dict:
    with _state_lock:
        initialized = _initialized
        enabled = _enabled
        alive = _worker_alive
        has_target = _latest["has_target"]
        center_x = _latest["center_x"]
        width = _latest["width"]
        wz = _latest["angular_z"]

    detail = ""
    if not initialized:
        status = "not_initialized"
    elif not enabled:
        status = "disabled"
    elif not alive:
        status = "error"
        detail = "human_track_node exited"
    elif not has_target:
        status = "searching"
    else:
        status = "following"

    return {
        "accepted": True,
        "enabled": enabled,
        "active": enabled and initialized and alive,
        "has_target": has_target,
        "center_x_px": float(center_x),
        "image_width_px": float(width),
        "angular_z": float(wz),
        "status": status,
        "detail": detail,
    }


def _track_impl(operation: str) -> dict:
    global _enabled
    op = str(operation or "").strip().lower()
    if op not in ("enable", "disable", "status"):
        return {
            "accepted": False,
            "enabled": _enabled,
            "active": _enabled and _initialized and _worker_alive,
            "has_target": False,
            "center_x_px": 0.0,
            "image_width_px": 0.0,
            "angular_z": 0.0,
            "status": "error",
            "detail": f"unknown operation {operation!r} (enable|disable|status)",
        }
    if op == "enable":
        with _state_lock:
            _enabled = True
        _send_command("enable")
        _set_latest(has_target=False, angular_z=0.0)
    elif op == "disable":
        with _state_lock:
            _enabled = False
        _send_command("disable")
        _publish_real(0.0)
        _set_latest(has_target=False, angular_z=0.0)
    else:  # status
        _send_command("status")
    return _status_dict()


# ── gRPC servicer + MCP tool ────────────────────────────────────────────────
class _TrackServicer(contracts_grpc.RobonixServiceHumanTrackTrackServicer):
    def Track(self, request, context):
        out = _track_impl(request.operation)
        return human_track_pb2.Track_Response(**out)


@track.mcp("robonix/service/human_track/track")
def track_tool(req: McpTrackRequest) -> McpTrackResponse:
    """Enable/disable turn-to-face-person following or report status."""
    out = _track_impl(req.operation)
    if not out["accepted"]:
        raise RuntimeError(out["detail"])
    return McpTrackResponse(**out)


track.attach_grpc_servicer("robonix/service/human_track/track", _TrackServicer())


# ── C++ node start/stop ─────────────────────────────────────────────────────
def _build_node_args(cfg: dict, rgb_topic: str,
                     track_topic: str, engine_path: str, binary: str,
                     enabled_on_init: bool) -> list[str]:
    return [
        binary,
        "--rgb-topic", rgb_topic,
        "--out-topic", track_topic,
        "--engine", engine_path,
        "--imgsz", str(int(cfg.get("imgsz", 640))),
        "--conf", repr(float(cfg.get("conf", 0.25))),
        "--iou", repr(float(cfg.get("iou", 0.45))),
        "--search-ratio", repr(float(cfg.get("search_ratio", 0.3))),
        "--alpha", repr(float(cfg.get("alpha", 0.3))),
        "--lose-frames", str(int(cfg.get("lose_frames", 5))),
        "--angular-gain", repr(float(cfg.get("angular_gain", 1.5))),
        "--max-angular-z", repr(float(cfg.get("max_angular_z", 0.6))),
        "--deadband", repr(float(cfg.get("deadband", 0.05))),
        "--deadband-on", repr(float(cfg.get("deadband_on", 0.10))),
        "--invert-turn", "true" if _as_bool(cfg.get("invert_turn"), False) else "false",
        "--target-timeout-s", repr(float(cfg.get("target_timeout_s", 0.5))),
        "--rgb-qos", str(cfg.get("rgb_qos", "best_effort")),
        "--control-hz", repr(float(cfg.get("control_hz", 50.0))),
        "--enabled", "true" if enabled_on_init else "false",
        "--node-name", "human_track_cpp",
    ]


def _destroy_ros_handles() -> None:
    global _track_sub, _cmd_vel_pub
    if _track_sub is not None or _cmd_vel_pub is not None:
        try:
            node = RosBackend.get().node
            if _track_sub is not None:
                node.destroy_subscription(_track_sub)
            if _cmd_vel_pub is not None:
                node.destroy_publisher(_cmd_vel_pub)
        except Exception as e:  # noqa: BLE001
            log.debug("destroy ros handles failed: %s", e)
    _track_sub = None
    _cmd_vel_pub = None


# ── Lifecycle (Driver CMD_INIT / CMD_SHUTDOWN) ──────────────────────────────
@track.on_init
def init(cfg: dict):
    """REGISTERED -> INACTIVE. rbnx delivers config through Driver(CMD_INIT,
    config_json) (the only supported config path; nothing read from disk/env).
    Steps:

      1. Parse provider_ids / topic_remap;
      2. Discover RGB topic from Atlas (missing -> Deferred, wait for realsense_camera);
      3. Discover twist_in topic from Atlas (missing -> fall back to /cmd_vel);
      4. Start the C++ node (subscribes to RGB directly, publishes /track_cmd_vel);
         Python subscribes to /track_cmd_vel and forwards to real chassis cmd_vel.
    """
    global _initialized, _enabled, _worker_alive, _proc
    global _cmd_vel_pub, _track_sub
    global _stdout_thread, _stderr_thread, _monitor_thread, _perf_thread

    with _state_lock:
        if _initialized:
            return Ok()

    _import_ros2()

    providers = dict(cfg.get("provider_ids", {}) or {})
    remap = dict(cfg.get("topic_remap", {}) or {})

    rgb_topic = remap.get("rgb") or _resolve_endpoint(
        "robonix/primitive/camera/rgb", str(providers.get("rgb") or ""))
    if not rgb_topic:
        return Deferred(
            "missing robonix/primitive/camera/rgb (awaiting realsense_camera provider)"
        )

    cmd_vel_topic = remap.get("cmd_vel") or _resolve_endpoint(
        "robonix/primitive/chassis/twist_in", str(providers.get("cmd_vel") or ""))
    cmd_vel_topic = str(cmd_vel_topic or "/cmd_vel")

    track_topic = str(cfg.get("track_cmd_vel_topic") or DEFAULT_TRACK_CMD_VEL_TOPIC)

    raw_engine = cfg.get("engine")
    if not raw_engine:
        raw_weights = str(cfg.get("weights") or "")
        raw_engine = raw_weights if raw_weights.endswith(".engine") else DEFAULT_ENGINE
    engine_path = _resolve_path(str(raw_engine), track.pkg_root)

    binary = str(track.pkg_root / NODE_BIN_REL)
    if not os.path.isfile(binary):
        return Err(
            f"human_track_node binary not found at {binary!r}; run scripts/build.sh"
        )
    if not os.path.isfile(engine_path):
        return Err(
            f"TensorRT engine not found at {engine_path!r}; run scripts/build.sh"
        )

    enabled_on_init = _as_bool(cfg.get("enabled_on_init"), True)

    # Wait for the first frame (keep original behavior: quickly note camera not ready)
    ros = RosBackend.get()
    if not track.wait_for_topic(
            rgb_topic, _Image, float(cfg.get("camera_wait_s", 10.0))):
        log.warning("no RGB frame on %s within timeout — node will idle until stream starts",
                    rgb_topic)

    # Relay topic subscription + real cmd_vel publishing (both on the same RosBackend node)
    _cmd_vel_pub = ros.create_publisher(_Twist, cmd_vel_topic, 10)
    _track_sub = ros.create_subscription(
        _Twist, track_topic, _on_track_cmd_vel, qos="reliable")

    args = _build_node_args(cfg, rgb_topic, track_topic,
                            engine_path, binary, enabled_on_init)
    try:
        proc = subprocess.Popen(
            args,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
    except Exception as e:  # noqa: BLE001
        _destroy_ros_handles()
        return Err(f"failed to start human_track_node: {e}")

    with _proc_lock:
        _proc = proc
    _stop_event.clear()

    _stdout_thread = threading.Thread(
        target=_stdout_reader, args=(proc,), name="human-track-node-stdout", daemon=True)
    _stderr_thread = threading.Thread(
        target=_stderr_reader, args=(proc,), name="human-track-node-stderr", daemon=True)
    _monitor_thread = threading.Thread(
        target=_proc_monitor, args=(proc,), name="human-track-node-monitor", daemon=True)
    _stdout_thread.start()
    _stderr_thread.start()
    _monitor_thread.start()

    _perf_thread = threading.Thread(
        target=_perf_logger, name="human-track-perf", daemon=True)
    _perf_thread.start()

    time.sleep(0.3)
    if proc.poll() is not None:
        rc = proc.returncode
        with _proc_lock:
            _proc = None
        _stop_event.set()
        _destroy_ros_handles()
        return Err(f"human_track_node exited during startup (code={rc}); check logs")

    with _state_lock:
        _enabled = enabled_on_init
        _initialized = True
        _worker_alive = True
        _latest.update(has_target=False, center_x=0.0, width=0, angular_z=0.0)

    log.info("init complete: rgb=%s track_cmd_vel=%s cmd_vel=%s "
             "engine=%s enabled=%s",
             rgb_topic, track_topic, cmd_vel_topic, engine_path, _enabled)
    return Ok()


@track.on_shutdown
def shutdown():
    """INACTIVE/ACTIVE -> TERMINATED. Stop the robot and exit the C++ node."""
    global _initialized, _enabled, _worker_alive, _proc, _perf_thread
    with _state_lock:
        _enabled = False
    _stop_event.set()

    _send_command("disable")
    _send_command("quit")

    with _proc_lock:
        proc = _proc
        _proc = None

    if proc is not None:
        try:
            if proc.stdin is not None:
                proc.stdin.close()
        except Exception:  # noqa: BLE001
            pass
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            log.warning("human_track_node did not exit in time — terminating")
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    pass

    _publish_real(0.0)
    _destroy_ros_handles()

    for t in (_stdout_thread, _stderr_thread, _monitor_thread, _perf_thread):
        if t is not None and t.is_alive():
            t.join(timeout=1.0)

    with _state_lock:
        _initialized = False
        _worker_alive = False
        _latest.update(has_target=False, center_x=0.0, width=0, angular_z=0.0)
    return Ok()


def main() -> int:
    """Blocking. Service.run() registers human_track with atlas, serves Driver
    lifecycle + track gRPC/MCP, heartbeats, and dispatches CMD_INIT/CMD_SHUTDOWN
    to the callbacks above."""
    track.run()
    return 0


if __name__ == "__main__":
    main()
