#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""jaka_arm — Robonix arm primitive for the JAKA (jkrc) controller.

Owns `robonix/primitive/arm/*`:

  joint_states  topic_out  ROS 2 /jaka/joint_states (arm joints rad)
  end_pose      topic_out  ROS 2 /jaka/end_pose      (TCP pose, base frame)
  joint_command topic_in   ROS 2 /jaka/joint_command (position-only write)
  pos_command   topic_in   ROS 2 /jaka/pos_command   (TCP target; IK on provider)

The controller permits one active jkrc session and one global RS485 signal
table. This primitive owns that session and exposes the generic end-channel
transport as `robonix/primitive/jaka/rs485` (gRPC). End-effector primitives
(for example the TG-9801 gripper) use it instead of opening their own session;
this primitive carries no end-effector contracts or register semantics.

Frame, units and writable-field conventions are documented in CAPABILITY.md.
Motion commands are rejected while `motion_enabled` is false (default): a real
safety mode, not a fake disable; see config.spec.
"""
from __future__ import annotations

import hashlib
import json
import math
import queue
import threading
import time
import uuid

from robonix_api import Primitive, Ok, Err
from robonix_api.tool import mcp_contract
# Importing robonix_api above puts the generated proto modules on sys.path.
import arm_pb2
import jaka_pb2
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from pick_pilot_mcp import Empty_Request, Empty_Response, Exchange_Request, Exchange_Response

from .rs485 import handle_request as handle_rs485_request
from .driver import (
    JakaDriver,
    JOINT_COUNT,
    JOINT_LIMITS_DEG,
    JOINT_NAMES,
)

# The lifecycle driver contract is resolved as `<namespace>/driver`, so the
# namespace must be the arm contract prefix (robonix/primitive/arm/driver).
# The RS485 transport is a separate explicit contract ID; the namespace
# mismatch is advisory only.
provider = Primitive(id="jaka_arm", namespace="robonix/primitive/arm")

_BASE_FRAME = "base"
_CONTROLLED_FRAME = "flange"

# ---- module state -----------------------------------------------------------
_driver: JakaDriver | None = None
_cfg: dict = {}
_stop_event = threading.Event()
_state_thread: threading.Thread | None = None
_cmd_queue: "queue.Queue[tuple[str, object] | None]" = queue.Queue()
_cmd_thread: threading.Thread | None = None
_last_motion_warn_s = 0.0
_shutdown_done = False
_instance_id = ""
_configuration_revision = ""
_rpc_runs: dict[str, dict] = {}
_rpc_requests: dict[tuple[str, str], str] = {}
_rpc_lock = threading.Lock()
_rpc_runs_max = 512


# ---- lifecycle --------------------------------------------------------------
@provider.on_init
def init(cfg: dict):
    global _cfg, _instance_id, _configuration_revision
    ip = cfg.get("ip")
    if not ip:
        return Err("config `ip` is required (JAKA controller address)")
    _cfg = dict(cfg)
    _instance_id = f"jaka_arm-{uuid.uuid4().hex}"
    _configuration_revision = hashlib.sha256(
        json.dumps(
            {
                "base_frame_id": _BASE_FRAME,
                "controlled_frame_id": _CONTROLLED_FRAME,
                "joint_names": JOINT_NAMES,
                "joint_limits_deg": JOINT_LIMITS_DEG,
                "operations": [
                    "enable", "move_joints", "move_pose", "solve_ik", "stop",
                ],
                "path_types": ["CONTROLLER_PTP", "CARTESIAN_LINEAR"],
                "enable_policy": "REQUIRED",
                "joint_speed_rad_s": float(cfg.get("joint_speed_rad_s", 1.0)),
                "linear_speed_mm_s": float(cfg.get("linear_speed_mm_s", 100.0)),
                "move_timeout_s": float(cfg.get("move_timeout_s", 10.0)),
            },
            sort_keys=True,
            separators=(",", ":"),
        ).encode()
    ).hexdigest()

    topics = cfg.get("topics") or {}
    provider.create_publisher(
        contract_id="robonix/primitive/arm/joint_states",
        topic=topics.get("joint_states", "/jaka/joint_states"),
        msg_type=JointState,
        qos="reliable",
    )
    provider.create_publisher(
        contract_id="robonix/primitive/arm/end_pose",
        topic=topics.get("end_pose", "/jaka/end_pose"),
        msg_type=Pose,
        qos="reliable",
    )
    provider.create_subscription(
        contract_id="robonix/primitive/arm/joint_command",
        topic=topics.get("joint_command", "/jaka/joint_command"),
        msg_type=JointState,
        callback=_on_joint_command,
        qos="reliable",
    )
    provider.create_subscription(
        contract_id="robonix/primitive/arm/pos_command",
        topic=topics.get("pos_command", "/jaka/pos_command"),
        msg_type=Pose,
        callback=_on_pos_command,
        qos="reliable",
    )
    return Ok()


@provider.on_activate
def activate():
    global _driver, _state_thread, _cmd_thread
    seed_deg = None
    raw_seed = _cfg.get("grasp_ik_seed_deg")
    if raw_seed is not None:
        try:
            seed_deg = [float(v) for v in raw_seed]
        except (TypeError, ValueError):
            return Err("config `grasp_ik_seed_deg` must be a list of 6 finite floats")
        if len(seed_deg) != 6 or not all(math.isfinite(v) for v in seed_deg):
            return Err("config `grasp_ik_seed_deg` must be a list of 6 finite floats")
    if _driver is None:
        _driver = JakaDriver(
            ip=_cfg["ip"],
            joint_speed_rad_s=float(_cfg.get("joint_speed_rad_s", 1.0)),
            linear_speed_mm_s=float(_cfg.get("linear_speed_mm_s", 100.0)),
            reach_mse_threshold_deg2=float(_cfg.get("reach_mse_threshold_deg2", 1.0)),
            move_timeout_s=float(_cfg.get("move_timeout_s", 10.0)),
            ik_seed_deg=seed_deg,
            sdk_user=str(_cfg.get("sdk_user", "jaka_sdk")),
            sdk_password=str(_cfg.get("sdk_password", "")),
            web_user=str(_cfg.get("web_user", "jakazu7admin")),
            web_password=str(_cfg.get("web_password", "")),
            extio_submodule_id=int(_cfg.get("extio_submodule_id", 1)),
            extio_autostart=bool(_cfg.get("extio_autostart", False)),
            extio_start_timeout_s=float(_cfg.get("extio_start_timeout_s", 10.0)),
        )
        try:
            _driver.connect()
        except Exception as exc:  # noqa: BLE001
            _driver = None
            return Err(f"connect failed: {exc}")
    if _state_thread is None or not _state_thread.is_alive():
        _stop_event.clear()
        _state_thread = threading.Thread(target=_state_loop, daemon=True)
        _state_thread.start()
    if _cmd_thread is None or not _cmd_thread.is_alive():
        _cmd_thread = threading.Thread(target=_command_worker, daemon=True)
        _cmd_thread.start()
    return Ok()


@provider.on_deactivate
def deactivate():
    """Stop publishing and abort motion; keep the controller connection."""
    _stop_event.set()
    for thread in (_state_thread,):
        if thread is not None:
            thread.join(timeout=5.0)
    if _driver is not None:
        _driver.stop_motion()
    return Ok()


@provider.on_shutdown
def shutdown():
    """Final cleanup: stop threads, optional homing, power off, logout.

    The framework may invoke this twice on one teardown (Driver CMD_SHUTDOWN,
    then the process-signal fallback); the first call wins.
    """
    global _shutdown_done
    if _shutdown_done:
        return Ok()
    _shutdown_done = True
    _stop_event.set()
    if _cmd_thread is not None:
        # Sentinel before join: the worker blocks on get() until it sees None,
        # so joining first would stall for the full timeout.
        _cmd_queue.put(None)
    for thread in (_state_thread, _cmd_thread):
        if thread is not None:
            thread.join(timeout=5.0)
    if _driver is not None:
        _home_before_shutdown()
        _driver.disconnect()
    return Ok()


def _home_before_shutdown() -> None:
    """Best-effort move to `shutdown_home_joints` before power-off.

    Deployment opt-in: the key absent = no motion on exit. Respects the
    motion_enabled safety gate; bounded by the driver's move_timeout_s and
    never raises — power-off always proceeds. End-effector primitives are
    stopped first (Soma stops packages in reverse manifest order), so
    `jaka_gripper` has already released a held object before this move.
    """
    home = _cfg.get("shutdown_home_joints")
    if not home:
        return
    if not bool(_cfg.get("motion_enabled", False)):
        print("[jaka_arm] shutdown: motion_enabled is false; skipping homing",
              flush=True)
        return
    try:
        target = [float(v) for v in home]
    except (TypeError, ValueError):
        print(f"[jaka_arm] shutdown: invalid shutdown_home_joints {home!r}; "
              "skipping homing", flush=True)
        return
    print(f"[jaka_arm] shutdown: homing to "
          f"{[round(v, 3) for v in target]}", flush=True)
    try:
        if not _driver.move_joints_rad(target):
            print("[jaka_arm] shutdown: homing failed or timed out", flush=True)
    except Exception as exc:  # noqa: BLE001
        print(f"[jaka_arm] shutdown: homing failed: {exc}", flush=True)


# ---- ROS 2 callbacks (executor thread) --------------------------------------
def _on_joint_command(msg: JointState) -> None:
    _cmd_queue.put(("joint", msg))


def _on_pos_command(msg: Pose) -> None:
    _cmd_queue.put(("pose", msg))


# ---- command worker ---------------------------------------------------------
def _command_worker() -> None:
    while True:
        item = _cmd_queue.get()
        if item is None:
            return
        kind, payload = item
        try:
            if kind == "joint":
                _exec_joint_command(payload)
            else:
                _exec_pos_command(payload)
        except Exception as exc:  # noqa: BLE001
            print(f"[jaka_arm] command failed: {exc}", flush=True)


def _motion_denied() -> bool:
    """Motion gate with a rate-limited warning. True = command rejected."""
    if bool(_cfg.get("motion_enabled", False)):
        return False
    global _last_motion_warn_s
    now = time.monotonic()
    if now - _last_motion_warn_s > 10.0:
        _last_motion_warn_s = now
        print("[jaka_arm] motion command rejected: motion_enabled is false",
              flush=True)
    return True


def _exec_joint_command(msg: JointState) -> None:
    if _motion_denied():
        return
    names = list(msg.name)
    positions = list(msg.position)
    if len(names) != len(positions) or not names:
        print(f"[jaka_arm] joint_command: name/position length mismatch "
              f"({len(names)} vs {len(positions)})", flush=True)
        return
    unknown = set(names) - set(JOINT_NAMES)
    if unknown:
        print(f"[jaka_arm] joint_command: unknown joints {sorted(unknown)}",
              flush=True)
        return

    # Fill missing arm joints from current feedback so a subset is allowed.
    current = _driver.get_joint_positions_rad()
    if current is None:
        print("[jaka_arm] joint_command: no current joint feedback", flush=True)
        return
    target = dict(zip(JOINT_NAMES, current, strict=True))
    for name, value in zip(names, positions, strict=True):
        target[name] = float(value)

    if not _driver.move_joints_rad([target[n] for n in JOINT_NAMES]):
        print("[jaka_arm] joint_command: joint move failed", flush=True)


def _exec_pos_command(msg: Pose) -> None:
    if _motion_denied():
        return
    from scipy.spatial.transform import Rotation as R

    rpy = R.from_quat([msg.orientation.x, msg.orientation.y,
                       msg.orientation.z, msg.orientation.w]).as_euler("xyz")
    if not _driver.move_pose([msg.position.x, msg.position.y, msg.position.z],
                             [float(a) for a in rpy]):
        print("[jaka_arm] pos_command: move failed", flush=True)


# ---- publishers -------------------------------------------------------------
def _state_loop() -> None:
    hz = float(_cfg.get("state_publish_hz", 50.0))
    period = max(0.01, 1.0 / hz)
    while not _stop_event.wait(period):
        try:
            _publish_state_once()
        except Exception as exc:  # noqa: BLE001
            # A malformed frame must not kill the stream: log and keep the
            # loop alive (ported from the O6 arm-hand provider, where this
            # guard was added so one bad publish cannot stop all feedback).
            print(f"[jaka_arm] state publish failed: {exc}", flush=True)


def _publish_state_once() -> None:
    joints = _driver.get_joint_positions_rad()
    pose = _driver.get_tcp_pose()
    if joints is None:
        return
    state = JointState()
    state.header.frame_id = str(_cfg.get("base_frame", "world"))
    state.name = JOINT_NAMES
    state.position = list(joints)
    provider.emit("robonix/primitive/arm/joint_states", state)
    if pose is not None:
        from scipy.spatial.transform import Rotation as R

        pos, rpy = pose
        quat = R.from_euler("xyz", rpy).as_quat()
        end = Pose()
        end.position.x, end.position.y, end.position.z = pos
        end.orientation.x, end.orientation.y = quat[0], quat[1]
        end.orientation.z, end.orientation.w = quat[2], quat[3]
        provider.emit("robonix/primitive/arm/end_pose", end)


# ---- standard pick-stack MCP contracts -------------------------------------
# The services in the generic pick stack reach the arm through these MCP
# tools. Poses use the controller's own base frame, published as "base".
#
# The provider runs on Python 3.10 (jkrc is a 3.10 extension). There,
# robonix_api's shim annotates every MCP handler with typing.Any, which
# FastMCP treats as "wrap the result under a 'result' key" because Any is not
# a type before Python 3.11. Consumers read responses as a flat object with
# top-level "ok", so register these tools unstructured explicitly.
_MOTION_FRAME = "base"
_MOTIONS: dict[str, dict] = {}
_MOTIONS_LOCK = threading.Lock()
_MOTIONS_MAX = 128


def _register_mcp(contract_id: str):
    """Register an MCP tool with unstructured output (see the note above)."""
    def decorator(fn):
        provider._ensure_mcp_app()
        mcp_contract(
            provider._mcp_app, contract_id=contract_id, structured_output=False
        )(fn)
        fn._robonix_description = (fn.__doc__ or "").strip()
        provider._mcp_handlers.append(fn)
        return fn
    return decorator


def _envelope(payload: dict) -> Empty_Response:
    return Empty_Response(ok=True, message="", result_json=json.dumps(payload))


def _error(message: str) -> Empty_Response:
    return Empty_Response(ok=False, message=message, result_json="{}")


def _exchange(ok: bool, message: str = "", payload: dict | None = None) -> Exchange_Response:
    return Exchange_Response(
        ok=ok,
        message=message,
        result_json=json.dumps(payload) if payload is not None else "{}",
    )


def _stationary(tolerance_rad: float = 0.002, window_s: float = 0.05) -> bool:
    """Measured stillness: two joint samples, no motion beyond the tolerance."""
    if _driver is None:
        return False
    first = _driver.get_joint_positions_rad()
    time.sleep(window_s)
    second = _driver.get_joint_positions_rad()
    if first is None or second is None or len(first) != len(second):
        return False
    return max(abs(a - b) for a, b in zip(first, second, strict=True)) <= tolerance_rad


def _arm_state_payload() -> dict:
    if _driver is None:
        raise RuntimeError("provider is not active")
    joints = _driver.get_joint_positions_rad()
    pose = _driver.get_tcp_pose()
    if joints is None or pose is None:
        raise RuntimeError("no arm feedback from the controller")
    from scipy.spatial.transform import Rotation as R

    position, rpy = pose
    quaternion = R.from_euler("xyz", rpy).as_quat().tolist()
    enabled, faults = _driver.get_robot_status()
    return {
        "pose": {
            "frame_id": _MOTION_FRAME,
            "position_m": [float(v) for v in position],
            "quaternion_xyzw": [float(v) for v in quaternion],
        },
        "joints_rad": [float(v) for v in joints],
        "stationary": _stationary(),
        "enabled": enabled,
        "ready": enabled is True and not _driver.motion_active,
        "faults": faults,
    }


def _record_motion(operation_id: str, state: str, message: str = "") -> None:
    with _MOTIONS_LOCK:
        _MOTIONS[operation_id] = {"state": state, "message": message}
        while len(_MOTIONS) > _MOTIONS_MAX:
            _MOTIONS.pop(next(iter(_MOTIONS)))


def _motion_gate() -> None:
    if _driver is None:
        raise RuntimeError("provider is not active")
    if not bool(_cfg.get("motion_enabled", False)):
        raise RuntimeError("motion_enabled is false")


def _pose_rpy(pose: dict) -> tuple[list[float], list[float]]:
    from scipy.spatial.transform import Rotation as R

    position = [float(v) for v in pose["position_m"]]
    quaternion = [float(v) for v in pose["quaternion_xyzw"]]
    rpy = R.from_quat(quaternion).as_euler("xyz")
    return position, [float(v) for v in rpy]


@_register_mcp("robonix/primitive/arm/state_snapshot")
def arm_state_snapshot(msg: Empty_Request) -> Empty_Response:
    """Measured arm pose, joints, readiness, faults and motion state."""
    try:
        return _envelope(_arm_state_payload())
    except Exception as exc:  # noqa: BLE001
        return _error(str(exc))


@_register_mcp("robonix/primitive/arm/arm_capabilities")
def arm_capabilities(msg: Empty_Request) -> Empty_Response:
    """Static arm capabilities; poses use the native controller base frame."""
    return _envelope({
        "frame_id": _MOTION_FRAME,
        "native_pose_move": True,
        "native_linear_move": True,
        "stop": True,
        "ensure_enabled": True,
        "execute_trajectory": False,
    })


@_register_mcp("robonix/primitive/arm/check_pose")
def arm_check_pose(msg: Exchange_Request) -> Exchange_Response:
    """Controller IK and joint-limit check for one target pose; no motion."""
    try:
        if _driver is None:
            raise RuntimeError("provider is not active")
        request = json.loads(msg.request_json)
        position, rpy = _pose_rpy(request["pose"])
        ok, reason = _driver.check_pose(position, rpy)
        if not ok:
            return _exchange(False, reason)
        return _exchange(True, payload={"feasible": True})
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/native_move_pose")
def arm_native_move_pose(msg: Exchange_Request) -> Exchange_Response:
    """Move the controller to an SI base-frame pose; returns a run_id."""
    try:
        _motion_gate()
        request = json.loads(msg.request_json)
        position, rpy = _pose_rpy(request["pose"])
        path = str(request.get("path", "free"))
        if path not in ("free", "linear"):
            raise ValueError("path must be 'free' or 'linear'")
        scale = min(max(float(request.get("speed_scale", 1.0)), 0.01), 1.0)
        operation_id = uuid.uuid4().hex
        try:
            ok = _driver.move_pose(position, rpy, speed_scale=scale, path=path)
        except Exception as exc:  # noqa: BLE001
            _record_motion(operation_id, "FAILED", str(exc))
            return _exchange(True, payload={"run_id": operation_id, "state": "FAILED"})
        _record_motion(
            operation_id,
            "SUCCEEDED" if ok else "FAILED",
            "" if ok else (
                _driver.last_error
                or "motion failed or measured arrival was not confirmed"
            ),
        )
        return _exchange(
            True,
            payload={
                "run_id": operation_id,
                "state": "SUCCEEDED" if ok else "FAILED",
            },
        )
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/native_move_joints")
def arm_native_move_joints(msg: Exchange_Request) -> Exchange_Response:
    """Move the controller to a joint target; returns a run_id."""
    try:
        _motion_gate()
        request = json.loads(msg.request_json)
        joints = [float(v) for v in request["joints_rad"]]
        if len(joints) != JOINT_COUNT:
            raise ValueError(f"expected {JOINT_COUNT} joint positions")
        scale = min(max(float(request.get("speed_scale", 1.0)), 0.01), 1.0)
        operation_id = uuid.uuid4().hex
        try:
            ok = _driver.move_joints_rad(joints, speed_scale=scale)
        except Exception as exc:  # noqa: BLE001
            _record_motion(operation_id, "FAILED", str(exc))
            return _exchange(True, payload={"run_id": operation_id, "state": "FAILED"})
        _record_motion(
            operation_id,
            "SUCCEEDED" if ok else "FAILED",
            "" if ok else (
                _driver.last_error
                or "motion failed or measured arrival was not confirmed"
            ),
        )
        return _exchange(
            True,
            payload={
                "run_id": operation_id,
                "state": "SUCCEEDED" if ok else "FAILED",
            },
        )
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/native_motion_status")
def arm_native_motion_status(msg: Exchange_Request) -> Exchange_Response:
    """Read the terminal state of a previously started motion operation."""
    try:
        request = json.loads(msg.request_json)
        key = str(request["operation_id"])
        with _MOTIONS_LOCK:
            operation = dict(_MOTIONS.get(key, {}))
        if not operation:
            return _exchange(True, payload={"state": "NOT_FOUND"})
        return _exchange(True, payload=operation)
    except Exception as exc:  # noqa: BLE001
        return _exchange(False, str(exc))


@_register_mcp("robonix/primitive/arm/stop_motion")
def arm_stop_motion(msg: Empty_Request) -> Empty_Response:
    """Abort controller motion and report measured stillness."""
    if _driver is None:
        return _error("provider is not active")
    _driver.stop_motion()
    return _envelope({"stopped": _stationary(tolerance_rad=0.003, window_s=0.1)})


@_register_mcp("robonix/primitive/arm/ensure_enabled")
def arm_ensure_enabled(msg: Empty_Request) -> Empty_Response:
    """Enable a disabled controller once and report the measured state."""
    if _driver is None:
        return _error("provider is not active")
    enabled, faults = _driver.get_robot_status()
    if enabled is None:
        return _error("; ".join(faults) or "cannot read controller status")
    if not enabled:
        if not _driver.enable_once():
            return _error("the controller rejected the enable request")
        enabled, faults = _driver.get_robot_status()
        if enabled is None:
            return _error("enable sent but controller status unavailable: "
                          + "; ".join(faults))
        if not enabled:
            return _error("the controller did not report enabled after enable")
    return _envelope({
        "enabled": enabled,
        "ready": enabled and not _driver.motion_active,
        "faults": faults,
    })


# ---- standard arm RPC contracts (gRPC) -------------------------------------
def _quarter_turn_rpy(quaternion) -> list[float]:
    values = [float(v) for v in quaternion]
    if len(values) != 4 or not all(math.isfinite(v) for v in values):
        raise ValueError("quaternion_xyzw must contain four finite values")
    norm = math.sqrt(sum(v * v for v in values))
    if abs(norm - 1.0) > 0.001:
        raise ValueError("quaternion_xyzw must have unit norm")
    from scipy.spatial.transform import Rotation as R

    return [float(v) for v in R.from_quat(values).as_euler("xyz")]


def _rpc_pose_rpy(message) -> tuple[list[float], list[float]]:
    position = [float(v) for v in message.position_m]
    if len(position) != 3 or not all(math.isfinite(v) for v in position):
        raise ValueError("position_m must contain three finite values")
    return position, _quarter_turn_rpy(message.quaternion_xyzw)


def _rpc_check_deadline(deadline: float) -> None:
    now = time.time()
    if (
        isinstance(deadline, bool)
        or not math.isfinite(deadline)
        or deadline <= now
        or deadline > now + 300.0
    ):
        raise ValueError("deadline_unix_s must be finite and within the next 300 seconds")


def _rpc_check_preconditions(expected_instance: str, expected_revision: str) -> None:
    if expected_instance and expected_instance != _instance_id:
        raise ValueError("INSTANCE_MISMATCH: expected_instance_id does not match this arm instance")
    if expected_revision and expected_revision != _configuration_revision:
        raise ValueError(
            "CONFIGURATION_MISMATCH: expected_configuration_revision does not match this arm"
        )


def _rpc_validate_speed(speed_scale: float) -> float:
    if (
        isinstance(speed_scale, bool)
        or not math.isfinite(speed_scale)
        or not 0.0 < speed_scale <= 1.0
    ):
        raise ValueError("speed_scale must be finite and in (0, 1]")
    return float(speed_scale)


def _rpc_request_id(value: str) -> str:
    value = str(value or "").strip()
    if not value:
        raise ValueError("request_id is required")
    if len(value) > 128:
        raise ValueError("request_id must be at most 128 characters")
    return value


def _rpc_fingerprint(value) -> str:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def _rpc_prune_runs_locked() -> None:
    now = time.time()
    for run_id, record in list(_rpc_runs.items()):
        if record["state"] in ("PENDING", "RUNNING"):
            continue
        if now > max(float(record["deadline"]), float(record["completed"])) + 60.0:
            _rpc_runs.pop(run_id, None)
            _rpc_requests.pop((record["family"], record["request_id"]), None)


def _rpc_run_snapshot(record: dict) -> dict:
    return {
        "run_id": record["run_id"],
        "request_id": record["request_id"],
        "state": record["state"],
        "outcome": record["outcome"],
        "message": record["message"],
    }


def _rpc_start_run(
    family: str,
    request_id: str,
    fingerprint: str,
    deadline: float,
    action,
) -> tuple[dict | None, str]:
    with _rpc_lock:
        previous = _rpc_requests.get((family, request_id))
        if previous is not None:
            record = _rpc_runs.get(previous)
            if record is not None and record["fingerprint"] == fingerprint:
                return _rpc_run_snapshot(record), ""
            return None, "REQUEST_ID_CONFLICT: request_id was used with different parameters"
        if _driver is None:
            return None, "provider is not active"
        active = any(
            record["state"] in ("PENDING", "RUNNING")
            for record in _rpc_runs.values()
        )
        if _driver.motion_active or active:
            return None, "BUSY: previous motion not confirmed"
        _rpc_prune_runs_locked()
        if len(_rpc_runs) >= _rpc_runs_max:
            return None, "BUSY: motion result retention is full"
        run_id = uuid.uuid4().hex
        record = {
            "run_id": run_id,
            "request_id": request_id,
            "family": family,
            "fingerprint": fingerprint,
            "deadline": deadline,
            "state": "RUNNING",
            "outcome": "PENDING_RESULT",
            "message": "",
            "created": time.time(),
            "completed": 0.0,
            "cancel_requested": False,
        }
        _rpc_runs[run_id] = record
        _rpc_requests[(family, request_id)] = run_id
        snapshot = _rpc_run_snapshot(record)
    threading.Thread(
        target=_rpc_run_action, args=(run_id, family, action), daemon=True,
        name=f"arm-rpc-{family}",
    ).start()
    return snapshot, ""


def _rpc_run_action(run_id: str, family: str, action) -> None:
    ok = False
    message = ""
    try:
        ok = bool(action())
        if not ok:
            message = (
                (_driver.last_error if _driver is not None else "")
                or "motion failed or measured arrival was not confirmed"
            )
    except Exception as exc:  # noqa: BLE001
        message = str(exc)
    with _rpc_lock:
        record = _rpc_runs.get(run_id)
        if record is None:
            return
        if ok:
            state = "SUCCEEDED"
        elif record.get("cancel_requested"):
            state = "CANCELED"
        else:
            state = "FAILED"
        record.update(
            state=state,
            outcome="CONFIRMED",
            message=message,
            completed=time.time(),
        )


def _rpc_find_run(
    family: str, run_id: str, request_id: str
) -> dict | None:
    with _rpc_lock:
        if run_id:
            record = _rpc_runs.get(run_id)
        elif request_id:
            key = _rpc_requests.get((family, request_id))
            record = _rpc_runs.get(key) if key else None
        else:
            record = None
        if record is None or record["family"] != family:
            return None
        return dict(record)


@provider.grpc("robonix/primitive/arm/info")
def arm_rpc_info(request):
    """Static arm identity, frames, limits and supported operations."""
    if not _instance_id:
        return arm_pb2.GetArmInfo_Response(ok=False, message="provider is not initialized")
    return arm_pb2.GetArmInfo_Response(
        ok=True,
        message="",
        instance_id=_instance_id,
        configuration_revision=_configuration_revision,
        base_frame_id=_BASE_FRAME,
        controlled_frame_id=_CONTROLLED_FRAME,
        joint_names=list(JOINT_NAMES),
        lower_limits_rad=[math.radians(lo) for lo, _ in JOINT_LIMITS_DEG],
        upper_limits_rad=[math.radians(hi) for _, hi in JOINT_LIMITS_DEG],
        operations=["enable", "move_joints", "move_pose", "solve_ik", "stop"],
        path_types=["CONTROLLER_PTP", "CARTESIAN_LINEAR"],
        enable_policy="REQUIRED",
    )


@provider.grpc("robonix/primitive/arm/get_state")
def arm_rpc_get_state(request):
    """Read one measured arm state with acquisition time and pose validity."""
    try:
        if not _instance_id:
            raise RuntimeError("provider is not initialized")
        sampled_at = time.time()
        payload = _arm_state_payload()
        enabled = payload.get("enabled")
        faults = list(payload.get("faults") or [])
        if enabled is None:
            drive_state, control_source = "UNKNOWN", "UNKNOWN"
        else:
            drive_state = "ENABLED" if enabled else "DISABLED"
            control_source = "EXTERNAL"
        stationary = bool(payload.get("stationary")) and not _driver.motion_active
        pose = payload.get("pose") or {}
        state = arm_pb2.ArmState(
            instance_id=_instance_id,
            sampled_at_unix_s=sampled_at,
            control_source=control_source,
            drive_state=drive_state,
            motion_state="IDLE" if stationary else "EXECUTING",
            fault_state="PRESENT" if faults else "CLEAR",
            faults=faults,
            frame_id=_BASE_FRAME,
            controlled_frame_id=_CONTROLLED_FRAME,
            pose_valid=bool(pose),
            position_m=[float(v) for v in pose.get("position_m", [])],
            quaternion_xyzw=[float(v) for v in pose.get("quaternion_xyzw", [])],
            joint_names=list(JOINT_NAMES),
            positions_rad=[float(v) for v in payload.get("joints_rad", [])],
        )
        return arm_pb2.GetArmState_Response(ok=True, message="", state=state)
    except Exception as exc:  # noqa: BLE001
        return arm_pb2.GetArmState_Response(ok=False, message=str(exc))


@provider.grpc("robonix/primitive/arm/stop")
def arm_rpc_stop(request):
    """Stop arm motion and report standstill and queue clearance separately."""
    if _driver is None:
        return arm_pb2.Stop_Response(ok=False, message="provider is not active")
    with _rpc_lock:
        for record in _rpc_runs.values():
            if record["state"] in ("PENDING", "RUNNING"):
                record["cancel_requested"] = True
    _driver.stop_motion()
    deadline = time.monotonic() + 2.0
    while _driver.motion_active and time.monotonic() < deadline:
        time.sleep(0.05)
    stationary = _stationary(tolerance_rad=0.003, window_s=0.1)
    queue_cleared = not _driver.motion_active
    stopped = bool(stationary and queue_cleared)
    if stopped:
        with _rpc_lock:
            for record in _rpc_runs.values():
                if record["state"] in ("PENDING", "RUNNING"):
                    record.update(
                        state="CANCELED", outcome="CONFIRMED",
                        message="stop confirmed", completed=time.time(),
                    )
    return arm_pb2.Stop_Response(
        ok=True,
        message="" if stopped else "stop not confirmed by measured feedback",
        accepted=True,
        stopped=stopped,
        stationary_confirmed=bool(stationary),
        queue_cleared=bool(queue_cleared),
    )


@provider.grpc("robonix/primitive/arm/enable")
def arm_rpc_enable(request):
    """Request an enabled drive state and report measured agreement."""
    if _driver is None:
        return arm_pb2.Enable_Response(ok=False, message="provider is not active")
    if not request.enabled:
        return arm_pb2.Enable_Response(
            ok=False, message="disabling the drive is not supported", confirmed=False
        )
    enabled, faults = _driver.get_robot_status()
    if enabled is None:
        return arm_pb2.Enable_Response(
            ok=False, message="; ".join(faults) or "controller status unavailable",
            confirmed=False,
        )
    if not enabled:
        if not _driver.enable_once():
            return arm_pb2.Enable_Response(
                ok=False, message="the controller rejected the enable request",
                confirmed=False,
            )
        deadline = time.monotonic() + 2.0
        while True:
            enabled, faults = _driver.get_robot_status()
            if enabled is True:
                break
            if time.monotonic() >= deadline:
                return arm_pb2.Enable_Response(
                    ok=True,
                    message="enable dispatch not confirmed by measured feedback",
                    confirmed=False,
                )
            time.sleep(0.05)
    return arm_pb2.Enable_Response(ok=True, message="", confirmed=bool(enabled))


@provider.grpc("robonix/primitive/arm/solve_ik")
def arm_rpc_solve_ik(request):
    """Compute a joint solution for the controlled frame without motion."""
    try:
        if _driver is None:
            raise RuntimeError("provider is not active")
        if request.frame_id != _BASE_FRAME:
            raise ValueError("FRAME_MISMATCH: expected frame_id 'base'")
        position, rpy = _rpc_pose_rpy(request)
        joints = _driver.solve_ik_rad(position, rpy)
        if joints is None:
            raise ValueError("PATH_UNREACHABLE: no IK solution inside the joint limits")
        return arm_pb2.SolveIK_Response(
            ok=True, message="", joint_names=list(JOINT_NAMES), positions_rad=joints
        )
    except Exception as exc:  # noqa: BLE001
        return arm_pb2.SolveIK_Response(ok=False, message=str(exc))


@provider.grpc("robonix/primitive/arm/move_pose")
def arm_rpc_move_pose(request):
    """Submit a Cartesian target and return a run ID for completion checks."""
    try:
        _motion_gate()
        request_id = _rpc_request_id(request.request_id)
        _rpc_check_deadline(request.deadline_unix_s)
        _rpc_check_preconditions(
            request.expected_instance_id, request.expected_configuration_revision
        )
        if request.frame_id != _BASE_FRAME:
            raise ValueError("FRAME_MISMATCH: expected frame_id 'base'")
        if request.controlled_frame_id != _CONTROLLED_FRAME:
            raise ValueError("FRAME_MISMATCH: expected controlled_frame_id 'flange'")
        position, rpy = _rpc_pose_rpy(request)
        path = {"CONTROLLER_PTP": "free", "CARTESIAN_LINEAR": "linear"}.get(
            request.path_type
        )
        if path is None:
            raise ValueError("MISSING_CAPABILITY: unsupported path_type")
        speed = _rpc_validate_speed(request.speed_scale)
        fingerprint = _rpc_fingerprint({
            "position_m": position,
            "rpy": rpy,
            "path_type": request.path_type,
            "speed_scale": speed,
            "deadline_unix_s": float(request.deadline_unix_s),
        })
        record, error = _rpc_start_run(
            "move_pose", request_id, fingerprint, float(request.deadline_unix_s),
            lambda: _driver.move_pose(
                position, rpy, speed_scale=speed, path=path
            ),
        )
        if record is None:
            raise ValueError(error)
        return arm_pb2.MovePose_Response(
            ok=True,
            message=record["message"],
            accepted=True,
            run_id=record["run_id"],
            state=record["state"],
            outcome=record["outcome"],
        )
    except Exception as exc:  # noqa: BLE001
        return arm_pb2.MovePose_Response(ok=False, message=str(exc))


@provider.grpc("robonix/primitive/arm/move_joints")
def arm_rpc_move_joints(request):
    """Submit a named joint target and return a run ID for completion checks."""
    try:
        _motion_gate()
        request_id = _rpc_request_id(request.request_id)
        _rpc_check_deadline(request.deadline_unix_s)
        _rpc_check_preconditions(
            request.expected_instance_id, request.expected_configuration_revision
        )
        names = list(request.joint_names)
        positions = [float(v) for v in request.positions_rad]
        if (
            len(names) != JOINT_COUNT
            or len(set(names)) != JOINT_COUNT
            or set(names) != set(JOINT_NAMES)
            or len(positions) != JOINT_COUNT
            or not all(math.isfinite(v) for v in positions)
        ):
            raise ValueError("JOINT_SET_MISMATCH: provide each controlled joint once")
        by_name = dict(zip(names, positions, strict=True))
        ordered = [by_name[name] for name in JOINT_NAMES]
        for value, (lo, hi) in zip(ordered, JOINT_LIMITS_DEG, strict=True):
            if not lo <= math.degrees(value) <= hi:
                raise ValueError("JOINT_LIMIT: target outside joint limits")
        speed = _rpc_validate_speed(request.speed_scale)
        fingerprint = _rpc_fingerprint({
            "positions_rad": ordered,
            "speed_scale": speed,
            "deadline_unix_s": float(request.deadline_unix_s),
        })
        record, error = _rpc_start_run(
            "move_joints", request_id, fingerprint, float(request.deadline_unix_s),
            lambda: _driver.move_joints_rad(ordered, speed_scale=speed),
        )
        if record is None:
            raise ValueError(error)
        return arm_pb2.MoveJoints_Response(
            ok=True,
            message=record["message"],
            accepted=True,
            run_id=record["run_id"],
            state=record["state"],
            outcome=record["outcome"],
        )
    except Exception as exc:  # noqa: BLE001
        return arm_pb2.MoveJoints_Response(ok=False, message=str(exc))


def _arm_rpc_motion_status(family: str, request):
    record = _rpc_find_run(family, request.run_id, request.request_id)
    if record is None:
        return arm_pb2.MotionStatus_Response(
            ok=True, message="", known=False, run_id="", request_id="",
            state="UNKNOWN", outcome="INDETERMINATE",
        )
    return arm_pb2.MotionStatus_Response(
        ok=True,
        message=record["message"],
        known=True,
        run_id=record["run_id"],
        request_id=record["request_id"],
        state=record["state"],
        outcome=record["outcome"],
    )


@provider.grpc("robonix/primitive/arm/move_pose/status")
def arm_rpc_move_pose_status(request):
    """Look up one move_pose run without advancing execution."""
    return _arm_rpc_motion_status("move_pose", request)


@provider.grpc("robonix/primitive/arm/move_joints/status")
def arm_rpc_move_joints_status(request):
    """Look up one move_joints run without advancing execution."""
    return _arm_rpc_motion_status("move_joints", request)


def _arm_rpc_cancel(family: str, request):
    record = _rpc_find_run(family, request.run_id, request.request_id)
    if record is None:
        return arm_pb2.CancelMotion_Response(
            ok=True, message="unknown run", accepted=False, stopped=False, state="UNKNOWN"
        )
    active = record["state"] in ("PENDING", "RUNNING")
    if active:
        with _rpc_lock:
            live = _rpc_runs.get(record["run_id"])
            if live is not None:
                live["cancel_requested"] = True
        _driver.stop_motion()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            current = _rpc_find_run(family, record["run_id"], "")
            if current is not None and current["state"] not in ("PENDING", "RUNNING"):
                break
            if not _driver.motion_active:
                break
            time.sleep(0.05)
        time.sleep(0.02)
    stationary = _stationary(tolerance_rad=0.003, window_s=0.05)
    current = _rpc_find_run(family, record["run_id"], "")
    if current is None:
        return arm_pb2.CancelMotion_Response(
            ok=True, message="run record unavailable", accepted=False, stopped=False,
            state="UNKNOWN",
        )
    state = current["state"]
    if active and stationary and state in ("PENDING", "RUNNING"):
        with _rpc_lock:
            live = _rpc_runs.get(record["run_id"])
            if live is not None:
                live.update(
                    state="CANCELED", outcome="CONFIRMED",
                    message="canceled by request", completed=time.time(),
                )
                state = "CANCELED"
    stopped = bool(stationary and not _driver.motion_active)
    return arm_pb2.CancelMotion_Response(
        ok=True,
        message="" if stopped else "cancel not confirmed by measured feedback",
        accepted=True,
        stopped=stopped,
        state=state,
    )


@provider.grpc("robonix/primitive/arm/move_pose/cancel")
def arm_rpc_move_pose_cancel(request):
    """Cancel only the specified move_pose run."""
    return _arm_rpc_cancel("move_pose", request)


@provider.grpc("robonix/primitive/arm/move_joints/cancel")
def arm_rpc_move_joints_cancel(request):
    """Cancel only the specified move_joints run."""
    return _arm_rpc_cancel("move_joints", request)


# ---- RS485 end-channel transport (internal, for end-effector primitives) ---
def _rs485_response(ok: bool, message: str = "", payload: dict | None = None):
    return jaka_pb2.Rs485_Response(
        ok=ok,
        message=message,
        result_json=json.dumps(payload or {}),
    )


@provider.grpc("robonix/primitive/jaka/rs485")
def jaka_rs485_rpc(request):
    """Generic end-channel transport: RS485 ops and extended-IO analog ops."""
    try:
        if _driver is None:
            raise RuntimeError("provider is not active")
        transport = _driver.rs485_transport()
        if transport is None:
            raise RuntimeError("controller is not connected")
        ok, message, payload = handle_rs485_request(
            transport, request.request_json, motion_active=_driver.motion_active
        )
        return _rs485_response(ok, message, payload)
    except Exception as exc:  # noqa: BLE001
        return _rs485_response(False, str(exc))


if __name__ == "__main__":
    provider.run()
