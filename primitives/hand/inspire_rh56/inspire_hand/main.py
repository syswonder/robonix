#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Inspire Robots RH56 dexterous-hand primitive (Modbus RTU / USB serial).

Serves all ten current robonix/primitive/hand/* contracts over gRPC:

  robonix/primitive/hand/info                         rpc    axis layout
  robonix/primitive/hand/get_state                    rpc    fresh positions/motion/faults
  robonix/primitive/hand/move_finger                  rpc    (finger,type) target
  robonix/primitive/hand/move_joint                   rpc    per-axis target by name
  robonix/primitive/hand/set_finger_speed_limits      rpc    (finger,type) speed limit
  robonix/primitive/hand/set_finger_torque_limits     rpc    (finger,type) torque limit
  robonix/primitive/hand/set_joint_speed_limits       rpc    per-axis speed limit
  robonix/primitive/hand/set_joint_torque_limits      rpc    per-axis torque limit
  robonix/primitive/hand/state_finger                 stream current (finger,type) positions
  robonix/primitive/hand/state_joint                  stream current per-axis positions

The shared lifecycle Driver (robonix/lifecycle/driver) is auto-provided by the
framework. All normalized values crossing the gRPC surface are [0,1]; raw
RH56 register mappings and per-body limits live in inspire_hand.hand.
"""
from __future__ import annotations

import logging
import os
import threading

from robonix_api import Err, Ok, Primitive

from .hand import InspireHandConfig, InspireRh56Hand
from .validation import overlay_finger, overlay_joint

# `Primitive` adds the codegen output dirs to sys.path, so hand_pb2 must be
# imported after it. Provider id comes from RBNX_INSTANCE_NAME when the
# deployment names the instance explicitly.
inspire_hand = Primitive(
    id=os.environ.get("RBNX_INSTANCE_NAME", "inspire_hand"),
    namespace="robonix/primitive/hand",
)

import hand_pb2  # type: ignore[import-not-found]  # noqa: E402

log = logging.getLogger("inspire_hand")

_hand: InspireRh56Hand | None = None
_state_lock = threading.Lock()

_NOT_READY = "hand not initialized — Driver(CMD_INIT) failed or never ran"


def _fail_move_finger(message: str) -> "hand_pb2.MoveFinger_Response":
    return hand_pb2.MoveFinger_Response(ok=False, message=message)


def _expand_finger_updates(
    hand: InspireRh56Hand, updates: dict[tuple[str, str], float]
) -> dict[str, float]:
    axis_updates: dict[str, float] = {}
    for key, value in updates.items():
        for name in hand.finger_pairs[key]:
            axis_updates[name] = value
    return axis_updates


# ── gRPC handlers ───────────────────────────────────────────────────────────
@inspire_hand.grpc("robonix/primitive/hand/info")
def get_hand_info(request, context):
    """Query the six control axes and their (finger, type) mapping."""
    _ = request, context
    hand = _hand
    if hand is None:
        return hand_pb2.GetHandInfo_Response(ok=False, message=_NOT_READY)
    joints = [
        hand_pb2.JointInfo(
            finger=axis.finger,
            type=axis.type,
            joint_index=axis.joint_index,
            name=axis.name,
            description=axis.description,
        )
        for axis in hand.axes.values()
    ]
    return hand_pb2.GetHandInfo_Response(ok=True, message="", joints=joints)


@inspire_hand.grpc("robonix/primitive/hand/move_joint")
def move_joint(request, context):
    """Set axes by name (normalized [0,1]); unlisted axes hold their target."""
    _ = context
    hand = _hand
    if hand is None:
        return hand_pb2.MoveJoint_Response(ok=False, message=_NOT_READY)
    try:
        updates = overlay_joint(request.targets, hand.axes)
        hand.move_joint(updates)
    except ValueError as exc:
        return hand_pb2.MoveJoint_Response(ok=False, message=str(exc))
    except Exception as exc:  # noqa: BLE001 — Modbus/serial failure
        log.exception("move_joint hardware write failed")
        return hand_pb2.MoveJoint_Response(
            ok=False, message=f"hardware write failed: {exc}"
        )
    return hand_pb2.MoveJoint_Response(ok=True, message="")


@inspire_hand.grpc("robonix/primitive/hand/move_finger")
def move_finger(request, context):
    """Set finger pairs (normalized [0,1]); unlisted pairs hold their target."""
    _ = context
    hand = _hand
    if hand is None:
        return _fail_move_finger(_NOT_READY)
    try:
        updates = overlay_finger(request.targets, hand.finger_pairs)
        hand.move_joint(_expand_finger_updates(hand, updates))
    except ValueError as exc:
        return _fail_move_finger(str(exc))
    except Exception as exc:  # noqa: BLE001 — Modbus/serial failure
        log.exception("move_finger hardware write failed")
        return _fail_move_finger(f"hardware write failed: {exc}")
    return hand_pb2.MoveFinger_Response(ok=True, message="")


def _joint_limit_handler(request, response_cls, method_name: str):
    hand = _hand
    if hand is None:
        return response_cls(ok=False, message=_NOT_READY)
    try:
        updates = overlay_joint(request.limits, hand.axes)
        getattr(hand, method_name)(updates)
    except ValueError as exc:
        return response_cls(ok=False, message=str(exc))
    except Exception as exc:  # noqa: BLE001 — Modbus/serial failure
        log.exception("%s hardware write failed", method_name)
        return response_cls(ok=False, message=f"hardware write failed: {exc}")
    return response_cls(ok=True, message="")


@inspire_hand.grpc("robonix/primitive/hand/set_joint_speed_limits")
def set_joint_speed_limits(request, context):
    """Set per-axis speed limits by name (normalized [0,1], 1 = max)."""
    _ = context
    return _joint_limit_handler(
        request, hand_pb2.SetJointSpeedLimits_Response, "set_speed_limits"
    )


@inspire_hand.grpc("robonix/primitive/hand/set_joint_torque_limits")
def set_joint_torque_limits(request, context):
    """Set per-axis torque limits by name (normalized [0,1], 1 = max)."""
    _ = context
    return _joint_limit_handler(
        request, hand_pb2.SetJointTorqueLimits_Response, "set_torque_limits"
    )


def _finger_limit_handler(request, response_cls, method_name: str):
    hand = _hand
    if hand is None:
        return response_cls(ok=False, message=_NOT_READY)
    try:
        updates = overlay_finger(request.limits, hand.finger_pairs)
        getattr(hand, method_name)(_expand_finger_updates(hand, updates))
    except ValueError as exc:
        return response_cls(ok=False, message=str(exc))
    except Exception as exc:  # noqa: BLE001 — Modbus/serial failure
        log.exception("%s hardware write failed", method_name)
        return response_cls(ok=False, message=f"hardware write failed: {exc}")
    return response_cls(ok=True, message="")


@inspire_hand.grpc("robonix/primitive/hand/set_finger_speed_limits")
def set_finger_speed_limits(request, context):
    """Set per-finger speed limits (normalized [0,1], 1 = max)."""
    _ = context
    return _finger_limit_handler(
        request, hand_pb2.SetFingerSpeedLimits_Response, "set_speed_limits"
    )


@inspire_hand.grpc("robonix/primitive/hand/set_finger_torque_limits")
def set_finger_torque_limits(request, context):
    """Set per-finger torque limits (normalized [0,1], 1 = max)."""
    _ = context
    return _finger_limit_handler(
        request, hand_pb2.SetFingerTorqueLimits_Response, "set_torque_limits"
    )


@inspire_hand.grpc("robonix/primitive/hand/get_state")
def get_state(request, context):
    """Read one fresh measured state (positions, motion, faults)."""
    _ = request, context
    hand = _hand
    if hand is None:
        return hand_pb2.GetHandState_Response(ok=False, message=_NOT_READY)
    try:
        values, sampled_at, moving, faults = hand.read_state()
    except Exception as exc:  # noqa: BLE001 — Modbus/serial failure
        log.exception("get_state hardware read failed")
        return hand_pb2.GetHandState_Response(
            ok=False, message=f"hardware read failed: {exc}"
        )
    return hand_pb2.GetHandState_Response(
        ok=True,
        message="",
        state=hand_pb2.JointState(
            joints=[
                hand_pb2.JointValue(name=axis.name, value=values[axis.name])
                for axis in hand.axes.values()
            ]
        ),
        sampled_at_unix_s=sampled_at,
        moving=moving,
        faults=faults,
        contact_forces_valid=False,
        contacts=[],
    )


def _stream_timeout(hand: InspireRh56Hand) -> float:
    return min(1.0, 2.0 / hand.config.publish_rate_hz)


@inspire_hand.grpc("robonix/primitive/hand/state_joint")
def state_joint(request, context):
    """Stream current per-axis positions at the driver poll rate."""
    _ = request
    hand = _hand
    if hand is None:
        return
    after = -1
    timeout = _stream_timeout(hand)
    while context.is_active():
        seq, values = hand.wait_next_norm(after, timeout)
        if values is None or seq == after:
            continue
        after = seq
        yield hand_pb2.JointState(
            joints=[
                hand_pb2.JointValue(name=axis.name, value=values[axis.name])
                for axis in hand.axes.values()
            ]
        )


@inspire_hand.grpc("robonix/primitive/hand/state_finger")
def state_finger(request, context):
    """Stream current per-finger positions at the driver poll rate."""
    _ = request
    hand = _hand
    if hand is None:
        return
    after = -1
    timeout = _stream_timeout(hand)
    pairs = hand.finger_pairs
    while context.is_active():
        seq, values = hand.wait_next_norm(after, timeout)
        if values is None or seq == after:
            continue
        after = seq
        fingers = []
        for (finger, ftype), names in pairs.items():
            value = sum(values[n] for n in names) / len(names)
            fingers.append(
                hand_pb2.FingerValue(finger=finger, type=ftype, value=value)
            )
        yield hand_pb2.FingerState(fingers=fingers)


# ── lifecycle ───────────────────────────────────────────────────────────────
@inspire_hand.on_init
def init(cfg):
    """Open the hand, seed caches and start polling without writing ANGLE_SET."""
    global _hand
    with _state_lock:
        old, _hand = _hand, None
    if old is not None:
        try:
            old.close()
        except Exception:  # noqa: BLE001 — best-effort cleanup
            log.exception("error while closing previous hand before re-init")
    try:
        config = InspireHandConfig.from_config(cfg)
        hand = InspireRh56Hand.open(config)
    except Exception as exc:  # noqa: BLE001 — surface any bind failure
        log.exception("init failed")
        return Err(str(exc))
    hand.start_polling()
    with _state_lock:
        _hand = hand
    log.info(
        "ready: port=%s baudrate=%d slave_id=%d axes=%s poll=%.1fHz "
        "init_force_g=%s max_force_g=%d max_speed_raw=%d error=%s",
        config.port,
        config.baudrate,
        config.slave_id,
        list(hand.axes),
        config.publish_rate_hz,
        config.init_force_g,
        config.max_force_g,
        config.max_speed_raw,
        hand.last_error_raw,
    )
    return Ok()


@inspire_hand.on_shutdown
def shutdown():
    """Stop polling and release the serial port without commanding motion."""
    global _hand
    with _state_lock:
        hand, _hand = _hand, None
    if hand is not None:
        try:
            hand.close()
            log.info("shutdown: polling stopped, serial port closed (no motion)")
        except Exception:  # noqa: BLE001 — best-effort cleanup
            log.exception("error while closing hand")
    return Ok()


def main() -> int:
    inspire_hand.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
