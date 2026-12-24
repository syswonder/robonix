#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""jaka_gripper — Robonix gripper primitive for the TG-9801 on JAKA end RS485.

Owns the standard gripper contracts (`robonix/primitive/gripper/*`):

  state          topic_out  ROS 2 /jaka/gripper/state (GripperState; one
                            message per acquisition round)
  state_snapshot rpc        MCP cached holding/motion/opening snapshot
  get_state      rpc        gRPC measured GripperState + faults
  info           rpc        ROS 2 /jaka/gripper/info + MCP metadata
  grip           rpc        ROS 2 /jaka/gripper/grip + MCP adaptive close
  open           rpc        ROS 2 /jaka/gripper/open + MCP open endpoint

`gripper/move` and `gripper/stop` are deliberately not declared: the TG-9801
has no verified absolute-width command and no halt command.

The gripper hangs on the JAKA controller's end RS485L channel. The controller
permits one active jkrc session, so this primitive does not log in itself: the
`jaka_arm` primitive owns the session and serves the raw RS485 transport
(`robonix/primitive/jaka/rs485`). Deploy `jaka_arm` before `jaka_gripper` in
the manifest; Soma stops packages in reverse order, so the gripper releases a
held object before the arm homes and powers off.

Motion commands (`grip` / `open`) are rejected while `motion_enabled` is false
(default): a real safety mode, not a fake disable. See CAPABILITY.md/config.spec.
"""
from __future__ import annotations

import json
import threading
import time
from types import SimpleNamespace

from robonix_api import Primitive, Ok, Err
from robonix_api.ros import RosBackend
from robonix_api.tool import mcp_contract
# Importing robonix_api above puts the generated proto modules on sys.path.
import gripper_pb2
from gripper.msg import GripperState
from gripper.srv import GetGripperInfo, Grip, Open
from pick_pilot_mcp import Empty_Request, Empty_Response
from gripper_mcp import (
    GetGripperInfo_Request,
    Grip_Request,
    Open_Request,
)

from . import gripper_contract as gc
from .gripper import Tg9801Gripper
from .transport import ArmBusy, ArmRs485Client, Rs485ClientError

provider = Primitive(id="jaka_gripper", namespace="robonix/primitive/gripper")

RS485_CHANNEL = 1
RS485_SLAVE_ID = 1
RS485_BAUDRATE = 115200
DEFAULT_OPEN_POS = 0
DEFAULT_CLOSE_POS = 1000

# Quiet gap after each acquisition round. A round costs ~2.6 s on the RS485
# signal-table path (two single-entry reads), so state refreshes at ~0.3 Hz;
# the gap keeps the bus idle long enough for a pending grip/release write.
GRIPPER_ROUND_GAP_S = 0.5

# ---- module state -----------------------------------------------------------
_cfg: dict = {}
_stop_event = threading.Event()
_state_thread: threading.Thread | None = None
_client: ArmRs485Client | None = None
_gripper: Tg9801Gripper | None = None
_open_pos = DEFAULT_OPEN_POS
_close_pos = DEFAULT_CLOSE_POS
_measure_lock = threading.Lock()
_opening_m: float | None = None
_device_state: int | None = None
_acquired_mono: float | None = None
_shutdown_done = False


# ---- lifecycle --------------------------------------------------------------
@provider.on_init
def init(cfg: dict):
    global _cfg
    arm_provider_id = str(cfg.get("arm_provider_id", "jaka_arm")).strip()
    if not arm_provider_id:
        return Err("config `arm_provider_id` must not be empty")
    try:
        force = int(cfg.get("gripper_force", 50))
        speed = int(cfg.get("gripper_speed", 1100))
    except (TypeError, ValueError):
        return Err("config `gripper_force`/`gripper_speed` must be integers")
    if not 0 <= force <= 100:
        return Err("config `gripper_force` must be in 0..100")
    if not 200 <= speed <= 1500:
        return Err("config `gripper_speed` must be in 200..1500")
    _cfg = dict(cfg)
    _cfg["arm_provider_id"] = arm_provider_id
    _cfg["gripper_force"] = force
    _cfg["gripper_speed"] = speed

    topics = cfg.get("topics") or {}
    provider.create_publisher(
        contract_id="robonix/primitive/gripper/state",
        topic=topics.get("gripper_state", "/jaka/gripper/state"),
        msg_type=GripperState,
        qos="reliable",
    )
    _create_gripper_services(cfg.get("services") or {})
    return Ok()


def _create_gripper_services(services: dict) -> None:
    """Serve gripper/info, gripper/grip and gripper/open over ROS 2.

    Created during init, before activation, so Atlas sees them alongside the
    topic. Only the rpc contracts the device can actually honour are here.
    """
    node = RosBackend.get().node
    endpoints = (
        ("robonix/primitive/gripper/info", "info", GetGripperInfo,
         _on_gripper_info,
         "Static gripper metadata: opening-width range, accepted grip forms "
         "and configurable speed settings."),
        ("robonix/primitive/gripper/grip", "grip", Grip,
         _on_gripper_grip,
         "Close adaptively; observe gripper/state for contact and measured "
         "opening."),
        ("robonix/primitive/gripper/open", "open", Open,
         _on_gripper_open,
         "Open to the configured endpoint; observe gripper/state."),
    )
    for contract_id, name, srv_type, handler, description in endpoints:
        endpoint = services.get(name, f"/jaka/gripper/{name}")
        node.create_service(srv_type, endpoint, handler)
        provider.declare_ros2_service(
            contract_id=contract_id, service=endpoint, description=description,
        )


def _connect_arm_transport() -> ArmRs485Client:
    client = ArmRs485Client(provider, _cfg["arm_provider_id"])
    client.connect()
    return client


@provider.on_activate
def activate():
    global _client, _gripper, _state_thread, _open_pos, _close_pos
    if _client is None:
        try:
            _client = _connect_arm_transport()
        except Exception as exc:  # noqa: BLE001
            return Err(
                f"arm RS485 transport unavailable (provider "
                f"{_cfg['arm_provider_id']!r}; deploy jaka_arm first): {exc}"
            )
    if _gripper is None:
        _gripper = Tg9801Gripper(_client, slave_id=RS485_SLAVE_ID)
        try:
            _client.configure(RS485_CHANNEL, RS485_SLAVE_ID, RS485_BAUDRATE)
        except Exception as exc:  # noqa: BLE001
            _gripper = None
            _client.close()
            _client = None
            return Err(f"RS485 channel configure failed: {exc}")

        try:
            code = _gripper.set_target_force(_cfg["gripper_force"])
        except Exception as exc:  # noqa: BLE001
            print(f"[jaka_gripper] set_target_force failed: {exc}", flush=True)
        else:
            if code != 0:
                print(f"[jaka_gripper] set_target_force rejected (code {code})",
                      flush=True)

        # Wait for the gripper to be ready: a ready device draws current.
        # A single read costs ~1.3 s, so this loop is bounded to eight tries.
        ready = False
        for _ in range(8):
            try:
                current = _gripper.read_current()
            except Exception as exc:  # noqa: BLE001
                print(f"[jaka_gripper] readiness read failed: {exc}", flush=True)
                current = None
            if current:
                ready = True
                break
        if not ready:
            print("[jaka_gripper] warning: gripper current reads 0; check the "
                  "RS485 wiring and channel configuration", flush=True)

        # Cache travel endpoints for opening normalization; controller reads
        # are occasionally bogus (0/0), fall back to measured travel.
        try:
            open_pos = _gripper.read_open_position()
            close_pos = _gripper.read_close_position()
        except Exception as exc:  # noqa: BLE001
            print(f"[jaka_gripper] endpoint read failed: {exc}", flush=True)
            open_pos, close_pos = None, None
        valid = (
            open_pos is not None and close_pos is not None
            and open_pos != close_pos
            and 0 <= open_pos <= 1000 and 0 <= close_pos <= 1000
        )
        if valid:
            _open_pos, _close_pos = open_pos, close_pos
        else:
            _open_pos, _close_pos = DEFAULT_OPEN_POS, DEFAULT_CLOSE_POS
        print(
            f"[jaka_gripper] TG-9801 travel: close={_close_pos} open={_open_pos}"
            f"{'' if valid else ' (fallback, reads invalid)'}",
            flush=True,
        )

    if _state_thread is None or not _state_thread.is_alive():
        _stop_event.clear()
        _state_thread = threading.Thread(target=_gripper_loop, daemon=True)
        _state_thread.start()
    return Ok()


@provider.on_deactivate
def deactivate():
    """Stop acquiring and close the arm transport; keep the configuration."""
    global _client, _gripper
    _stop_event.set()
    if _state_thread is not None:
        # An in-flight RS485 round can take ~2.6 s before it notices the stop.
        _state_thread.join(timeout=5.0)
    if _client is not None:
        _client.close()
    _client = None
    _gripper = None
    return Ok()


@provider.on_shutdown
def shutdown():
    """Stop acquiring, release a held object, and close the transport.

    The primitive is stopped before `jaka_arm` (reverse manifest order), so
    the controller session is still available for the release command and the
    arm's shutdown homing never drags a held object.
    """
    global _shutdown_done, _client, _gripper
    if _shutdown_done:
        return Ok()
    _shutdown_done = True
    _stop_event.set()
    if _state_thread is not None:
        _state_thread.join(timeout=5.0)
    if bool(_cfg.get("motion_enabled", False)):
        _release_on_shutdown()
    if _client is not None:
        _client.close()
    _client = None
    _gripper = None
    return Ok()


def _release_on_shutdown() -> None:
    """Best-effort open so a held object is released before arm power-off."""
    created_client = None
    client = _client
    gripper = _gripper
    try:
        if client is None or gripper is None:
            created_client = _connect_arm_transport()
            created_client.configure(RS485_CHANNEL, RS485_SLAVE_ID, RS485_BAUDRATE)
            client = created_client
            gripper = Tg9801Gripper(client, slave_id=RS485_SLAVE_ID)
        code = gripper.release(_cfg["gripper_speed"])
        if code != 0:
            print(f"[jaka_gripper] shutdown: gripper open rejected "
                  f"(code {code})", flush=True)
        else:
            print("[jaka_gripper] shutdown: gripper opened", flush=True)
    except Exception as exc:  # noqa: BLE001
        print(f"[jaka_gripper] shutdown: gripper open failed: {exc}", flush=True)
    finally:
        if created_client is not None:
            created_client.close()


# ---- gripper contract services (executor thread) ----------------------------
def _gripper_command_gate(resp) -> bool:
    """Common rejection path for gripper motion. True = may dispatch."""
    if _gripper is None:
        resp.ok, resp.message = False, "provider is not active"
        return False
    if not bool(_cfg.get("motion_enabled", False)):
        resp.ok, resp.message = False, "motion_enabled is false"
        return False
    return True


def _on_gripper_grip(req, resp):
    reason = gc.validate_grip(
        req.relative_effort, req.relative_speed,
        req.expected_object_width_valid, req.expected_object_width_m,
    )
    if reason is not None:
        resp.ok, resp.message = False, reason
        return resp
    if not _gripper_command_gate(resp):
        return resp
    speed = gc.relative_speed(req.relative_speed, _cfg["gripper_speed"])
    try:
        code = _gripper.grip(speed)
    except (ArmBusy, Rs485ClientError) as exc:
        resp.ok, resp.message = False, str(exc)
        return resp
    resp.ok = code == 0
    resp.message = "" if resp.ok else "the controller rejected the grip command"
    return resp


def _on_gripper_open(req, resp):
    reason = gc.validate_open(req.relative_speed)
    if reason is not None:
        resp.ok, resp.message = False, reason
        return resp
    if not _gripper_command_gate(resp):
        return resp
    speed = gc.relative_speed(req.relative_speed, _cfg["gripper_speed"])
    try:
        code = _gripper.release(speed)
    except (ArmBusy, Rs485ClientError) as exc:
        resp.ok, resp.message = False, str(exc)
        return resp
    resp.ok = code == 0
    resp.message = "" if resp.ok else "the controller rejected the open command"
    return resp


def _on_gripper_info(_req, resp):
    """Static metadata: what this gripper can actually do, not what it might."""
    resp.ok = True
    resp.message = ""
    resp.grip_effort_configurable = gc.GRIP_EFFORT_CONFIGURABLE
    resp.move_speed_configurable = gc.MOVE_SPEED_CONFIGURABLE
    resp.grip_speed_configurable = gc.GRIP_SPEED_CONFIGURABLE
    resp.open_speed_configurable = gc.OPEN_SPEED_CONFIGURABLE
    resp.opening_width_range_valid = gc.OPENING_WIDTH_RANGE_VALID
    resp.min_opening_width_m = gc.MIN_OPENING_M
    resp.max_opening_width_m = gc.MAX_OPENING_M
    resp.gripping_force_range_valid = gc.GRIPPING_FORCE_RANGE_VALID
    resp.min_gripping_force_n = 0.0
    resp.max_gripping_force_n = 0.0
    resp.grip_with_expected_object_width_supported = (
        gc.GRIP_WITH_EXPECTED_WIDTH_SUPPORTED)
    resp.grip_without_expected_object_width_supported = (
        gc.GRIP_WITHOUT_EXPECTED_WIDTH_SUPPORTED)
    return resp


# ---- acquisition and publishing --------------------------------------------
def _record_measurement(opening, device_state, acquired) -> None:
    global _opening_m, _device_state, _acquired_mono
    with _measure_lock:
        _opening_m = opening
        _device_state = device_state
        _acquired_mono = acquired


def _measurement():
    with _measure_lock:
        return _opening_m, _device_state, _acquired_mono


def _acquire_round():
    """Read opening + holding state once; None when the arm is moving.

    A failed register read still produces a round (with that observation
    invalidated), never a republished old value as fresh. While the arm is
    moving the round is skipped and the cached acquisition time stays frozen.
    """
    if _gripper is None:
        return None
    started = time.monotonic()
    try:
        pos = _gripper.read_position()
    except ArmBusy:
        return None
    except Exception as exc:  # noqa: BLE001
        print(f"[jaka_gripper] position read failed: {exc}", flush=True)
        pos = None
    try:
        device_state = _gripper.read_state()
    except ArmBusy:
        return None
    except Exception as exc:  # noqa: BLE001
        print(f"[jaka_gripper] state read failed: {exc}", flush=True)
        device_state = None
    opening = gc.opening_from_position(pos, _open_pos, _close_pos)
    _record_measurement(opening, device_state, started)
    return opening, device_state, started


def _publish_gripper_state(snapshot) -> None:
    """Emit one GripperState per acquisition round (not per publish tick)."""
    open_m, device_state, acquired = snapshot
    msg = GripperState()
    if open_m is None:
        # The contract wants the affected observation invalidated, not the
        # last value republished as if it were fresh.
        msg.opening_width_valid = False
        msg.opening_width_m = 0.0
    else:
        msg.opening_width_valid = True
        msg.opening_width_m = float(open_m)
    msg.grasp_state = gc.grasp_state(device_state)
    msg.motion_state = gc.motion_state(device_state)
    if acquired is not None:
        # The contract wants the acquisition instant, not the publication one.
        wall = time.time() - (time.monotonic() - acquired)
        msg.stamp.sec = int(wall)
        msg.stamp.nanosec = int((wall - int(wall)) * 1e9)
    provider.emit("robonix/primitive/gripper/state", msg)


def _gripper_loop() -> None:
    while not _stop_event.is_set():
        snapshot = _acquire_round()
        if snapshot is None:
            _stop_event.wait(0.5)
            continue
        _publish_gripper_state(snapshot)
        _stop_event.wait(GRIPPER_ROUND_GAP_S)


# ---- standard pick-stack MCP contracts -------------------------------------
# The provider runs on Python 3.10. There, robonix_api's shim annotates every
# MCP handler with typing.Any, which FastMCP treats as "wrap the result under
# a 'result' key" because Any is not a type before Python 3.11. Consumers read
# responses as a flat object with top-level "ok", so register these tools
# unstructured explicitly.
def _register_mcp(contract_id: str):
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


def _state_payload() -> dict:
    opening, device_state, acquired = _measurement()
    if acquired is None or device_state is None:
        raise RuntimeError("no gripper feedback yet")
    return {
        "holding": gc.is_holding(device_state),
        "moving": device_state == gc.DEVICE_MOVING,
        "sampled_at_unix_s": time.time() - (time.monotonic() - acquired),
        "opening_width_valid": opening is not None,
        "opening_width_m": float(opening) if opening is not None else 0.0,
        "faults": [],
    }


@_register_mcp("robonix/primitive/gripper/state_snapshot")
def gripper_state_snapshot(msg: Empty_Request) -> Empty_Response:
    """On-demand measured jaw opening, holding state and motion state."""
    try:
        return _envelope(_state_payload())
    except Exception as exc:  # noqa: BLE001
        return _error(str(exc))


@_register_mcp("robonix/primitive/gripper/info")
def gripper_info(msg: GetGripperInfo_Request) -> dict:
    """Static gripper metadata: width range and supported command forms."""
    response = SimpleNamespace()
    _on_gripper_info(msg, response)
    return {
        "ok": response.ok,
        "message": response.message,
        "grip_effort_configurable": response.grip_effort_configurable,
        "move_speed_configurable": response.move_speed_configurable,
        "grip_speed_configurable": response.grip_speed_configurable,
        "open_speed_configurable": response.open_speed_configurable,
        "opening_width_range_valid": response.opening_width_range_valid,
        "min_opening_width_m": response.min_opening_width_m,
        "max_opening_width_m": response.max_opening_width_m,
        "gripping_force_range_valid": response.gripping_force_range_valid,
        "min_gripping_force_n": response.min_gripping_force_n,
        "max_gripping_force_n": response.max_gripping_force_n,
        "grip_with_expected_object_width_supported":
            response.grip_with_expected_object_width_supported,
        "grip_without_expected_object_width_supported":
            response.grip_without_expected_object_width_supported,
    }


@_register_mcp("robonix/primitive/gripper/grip")
def gripper_grip(msg: Grip_Request) -> dict:
    """Close adaptively; observe gripper/state for contact and measured opening."""
    response = SimpleNamespace(ok=False, message="")
    _on_gripper_grip(msg, response)
    return {"ok": response.ok, "message": response.message}


@_register_mcp("robonix/primitive/gripper/open")
def gripper_open(msg: Open_Request) -> dict:
    """Open to the configured endpoint; observe gripper/state."""
    response = SimpleNamespace(ok=False, message="")
    _on_gripper_open(msg, response)
    return {"ok": response.ok, "message": response.message}


# ---- standard gripper gRPC contract ----------------------------------------
@provider.grpc("robonix/primitive/gripper/get_state")
def gripper_rpc_get_state(request):
    """Read one measured GripperState and device faults on demand."""
    if _gripper is None:
        return gripper_pb2.GetGripperState_Response(
            ok=False, message="provider is not active"
        )
    opening, device_state, acquired = _measurement()
    state = gripper_pb2.GripperState()
    if opening is None:
        state.opening_width_valid = False
        state.opening_width_m = 0.0
    else:
        state.opening_width_valid = True
        state.opening_width_m = float(opening)
    state.grasp_state = gc.grasp_state(device_state)
    state.motion_state = gc.motion_state(device_state)
    if acquired is not None:
        wall = time.time() - (time.monotonic() - acquired)
        state.stamp.sec = int(wall)
        state.stamp.nanosec = int((wall - int(wall)) * 1e9)
    response = gripper_pb2.GetGripperState_Response(
        ok=True, message="", faults=[]
    )
    response.state.CopyFrom(state)
    return response


if __name__ == "__main__":
    provider.run()
