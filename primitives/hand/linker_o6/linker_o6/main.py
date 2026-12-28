# SPDX-License-Identifier: MulanPSL-2.0
"""LinkerHand O6 primitive: robonix/primitive/hand/* contracts over gRPC.

Six control axes (see protocol.AXES), normalized [0,1]: position 1 = flexed,
speed/torque 1 = max. Three transports share one contract surface:

  can         direct SocketCAN (O6 or BeingBeyond D1 hand)
  rs485       USB/serial RS485 adapter, Modbus RTU
  jaka_rs485  O6 on the JAKA controller end RS485 channel, via the
              robonix/primitive/jaka/rs485 provider

No finger-level contracts and no ROS state streams are served; consumers read
the axis-to-finger mapping from `info`.
"""
from __future__ import annotations

import math
import os
import threading
import time

from robonix_api import Err, Ok, Primitive

from .protocol import (
    AXES,
    AXIS_NAMES,
    HAND_IDS,
    NUM_AXES,
    decode_faults,
)

o6_hand = Primitive(id="o6_hand", namespace="robonix/primitive/hand")

import hand_pb2  # type: ignore[import-not-found]  # noqa: E402

_NAMES = list(AXIS_NAMES)
_NAME2IDX = {name: i for i, name in enumerate(_NAMES)}
_NUM = NUM_AXES

assert [a[0] for a in AXES] == _NAMES

# get_state motion sampling: two fresh position replies at least this much
# time apart; one firmware step is 1/255, so half a step counts as motion.
_MOTION_WINDOW_S = 0.10
_MOTION_EPS = 0.5 / 255.0

# ── shared state ──────────────────────────────────────────────────────────────
_hand = None
_lock = threading.Lock()
# Last commanded position target (6-vector, [0,1]); unlisted axes hold it.
_targets = [0.0] * _NUM


# ── helpers ───────────────────────────────────────────────────────────────────
def _overlay(base, items):
    """Overlay named `items` onto a copy of `base`; reject invalid requests."""
    if len(items) == 0:
        return None, "empty request: no axes listed"
    out = list(base)
    seen = set()
    for it in items:
        name = it.name
        val = it.value
        if name not in _NAME2IDX:
            return None, f"unknown axis name: {name!r} (known: {_NAMES})"
        if name in seen:
            return None, f"duplicate axis name: {name!r}"
        seen.add(name)
        if not math.isfinite(val) or val < 0.0 or val > 1.0:
            return None, f"value out of range [0,1] for {name!r}: {val}"
        out[_NAME2IDX[name]] = float(val)
    return out, None


def _normalize_limit(values) -> list[float]:
    vals = [float(v) for v in values]
    if len(vals) != _NUM:
        raise ValueError(f"expected {_NUM} limit values, got {len(vals)}")
    if any(v > 1.0 for v in vals):
        vals = [v / 255.0 for v in vals]
    out = []
    for v in vals:
        if not math.isfinite(v) or v < 0.0 or v > 1.0:
            raise ValueError(f"limit value out of range [0,1]: {v}")
        out.append(v)
    return out


def resolve_config(cfg) -> dict:
    """Resolve transport and connection settings from config + env vars."""
    cfg = cfg or {}
    hand_type = str(
        cfg.get("hand_type")
        or os.environ.get("O6_HAND_TYPE")
        or os.environ.get("D1_HAND_TYPE")
        or "right"
    ).lower()
    port = str(cfg.get("modbus_port") or cfg.get("port") or os.environ.get("O6_HAND_PORT") or "")
    transport = cfg.get("transport") or cfg.get("bus") or os.environ.get("O6_HAND_TRANSPORT")
    if not transport:
        if port:
            transport = "rs485"
        elif cfg.get("arm_provider_id"):
            transport = "jaka_rs485"
        else:
            transport = "can"
    transport = str(transport).lower()
    can_iface = str(
        cfg.get("can_iface")
        or cfg.get("can_channel")
        or os.environ.get("O6_HAND_CAN")
        or os.environ.get("D1_HAND_CAN")
        or "can0"
    )
    default_baud = 1_000_000 if transport == "can" else 115200
    baudrate = int(
        cfg.get("baudrate")
        or os.environ.get("O6_HAND_BAUD")
        or os.environ.get("D1_HAND_BAUD")
        or default_baud
    )
    slave_id = cfg.get("slave_id")
    if slave_id in (None, ""):
        slave_id = HAND_IDS.get(hand_type, HAND_IDS["right"])
    conf = {
        "transport": transport,
        "hand_type": hand_type,
        "can_iface": can_iface,
        "baudrate": baudrate,
        "port": port,
        "slave_id": int(slave_id),
        "arm_provider_id": str(
            cfg.get("arm_provider_id") or os.environ.get("O6_HAND_ARM_PROVIDER") or ""
        ),
        "rs485_chn": int(cfg.get("rs485_chn") or os.environ.get("O6_HAND_RS485_CHN") or 1),
        "speed": _normalize_limit(cfg["speed"]) if cfg.get("speed") is not None else None,
        "torque": _normalize_limit(cfg["torque"]) if cfg.get("torque") is not None else None,
    }
    return conf


def _open_backend(conf: dict):
    transport = conf["transport"]
    if transport == "can":
        from .backend_can import CanHandBackend

        return CanHandBackend(
            hand_type=conf["hand_type"],
            can_iface=conf["can_iface"],
            baudrate=conf["baudrate"],
        )
    if transport == "rs485":
        if not conf["port"]:
            raise ValueError("transport rs485 requires modbus_port/port or O6_HAND_PORT")
        from .backend_rs485 import Rs485HandBackend

        return Rs485HandBackend(
            port=conf["port"],
            hand_type=conf["hand_type"],
            baudrate=conf["baudrate"],
            slave_id=conf["slave_id"],
        )
    if transport == "jaka_rs485":
        if not conf["arm_provider_id"]:
            raise ValueError("transport jaka_rs485 requires arm_provider_id")
        from .backend_jaka_rs485 import JakaRs485HandBackend

        return JakaRs485HandBackend(
            o6_hand,
            arm_provider_id=conf["arm_provider_id"],
            hand_type=conf["hand_type"],
            rs485_chn=conf["rs485_chn"],
            baudrate=conf["baudrate"],
            slave_id=conf["slave_id"],
        )
    raise ValueError(f"unknown transport {transport!r} (expected can|rs485|jaka_rs485)")


# ── gRPC handlers ─────────────────────────────────────────────────────────────
@o6_hand.grpc("robonix/primitive/hand/info")
def info(request, context):
    """Query the hand's control-axis layout (6 axes, self-describing)."""
    _ = request, context
    if _hand is None:
        return hand_pb2.GetHandInfo_Response(
            ok=False, message="hand not initialized — Driver(CMD_INIT) failed or never ran"
        )
    joints = [
        hand_pb2.JointInfo(
            finger=finger, type=typ, joint_index=ji, name=name, description=desc
        )
        for (name, finger, typ, ji, desc) in AXES
    ]
    return hand_pb2.GetHandInfo_Response(ok=True, message="", joints=joints)


@o6_hand.grpc("robonix/primitive/hand/move_joint")
def move_joint(request, context):
    """Set control-axis positions by name (normalized [0,1], 1=flexed)."""
    _ = context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.MoveJoint_Response(ok=False, message="hand not initialized")
        new, err = _overlay(_targets, request.targets)
        if err:
            return hand_pb2.MoveJoint_Response(ok=False, message=err)
        try:
            hand.set_joint_pos(new)
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.MoveJoint_Response(ok=False, message=f"set_joint_pos failed: {exc}")
        _targets[:] = new
    return hand_pb2.MoveJoint_Response(ok=True, message="")


@o6_hand.grpc("robonix/primitive/hand/set_joint_speed_limits")
def set_joint_speed_limits(request, context):
    """Set per-axis speed limit by name (normalized [0,1], 1=fastest)."""
    _ = context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.SetJointSpeedLimits_Response(ok=False, message="hand not initialized")
        try:
            cur = hand.get_speed()
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetJointSpeedLimits_Response(ok=False, message=f"read speed failed: {exc}")
        new, err = _overlay(cur, request.limits)
        if err:
            return hand_pb2.SetJointSpeedLimits_Response(ok=False, message=err)
        try:
            hand.set_speed(new)
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetJointSpeedLimits_Response(ok=False, message=f"set_speed failed: {exc}")
    return hand_pb2.SetJointSpeedLimits_Response(ok=True, message="")


@o6_hand.grpc("robonix/primitive/hand/set_joint_torque_limits")
def set_joint_torque_limits(request, context):
    """Set per-axis torque limit by name (normalized [0,1], 1=max)."""
    _ = context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.SetJointTorqueLimits_Response(ok=False, message="hand not initialized")
        try:
            cur = hand.get_torque()
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetJointTorqueLimits_Response(ok=False, message=f"read torque failed: {exc}")
        new, err = _overlay(cur, request.limits)
        if err:
            return hand_pb2.SetJointTorqueLimits_Response(ok=False, message=err)
        try:
            hand.set_torque(new)
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetJointTorqueLimits_Response(ok=False, message=f"set_torque failed: {exc}")
    return hand_pb2.SetJointTorqueLimits_Response(ok=True, message="")


@o6_hand.grpc("robonix/primitive/hand/get_state")
def get_state(request, context):
    """Read one measured acquisition (fresh positions, motion flag, faults)."""
    _ = request, context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.GetHandState_Response(
                ok=False, message="hand not initialized — Driver(CMD_INIT) failed or never ran"
            )
        sampled_at = time.time()
        try:
            first = hand.read_joint_pos()
            first_reply_at = time.monotonic()
            raw_faults = hand.read_faults()
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.GetHandState_Response(ok=False, message=f"read state failed: {exc}")

    # Wait out the motion window outside the lock so move_joint / shutdown
    # are not blocked for the whole observation.
    remaining = _MOTION_WINDOW_S - (time.monotonic() - first_reply_at)
    if remaining > 0.0:
        time.sleep(remaining)

    with _lock:
        if _hand is not hand:
            return hand_pb2.GetHandState_Response(
                ok=False, message="read state failed: hand changed during acquisition"
            )
        try:
            second = hand.read_joint_pos()
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.GetHandState_Response(ok=False, message=f"read state failed: {exc}")

    try:
        if len(first) != _NUM or len(second) != _NUM:
            raise ValueError(
                f"expected {_NUM} axes, got {len(first)} and {len(second)} position values"
            )
        faults = decode_faults(raw_faults)
    except Exception as exc:  # noqa: BLE001
        return hand_pb2.GetHandState_Response(ok=False, message=f"read state failed: {exc}")

    joints = [
        hand_pb2.JointValue(name=name, value=float(value))
        for name, value in zip(_NAMES, first)
    ]
    moving = any(abs(b - a) > _MOTION_EPS for a, b in zip(first, second))
    return hand_pb2.GetHandState_Response(
        ok=True,
        message="",
        state=hand_pb2.JointState(joints=joints),
        sampled_at_unix_s=float(sampled_at),
        moving=bool(moving),
        faults=faults,
        contact_forces_valid=False,
        contacts=[],
    )


# ── lifecycle ─────────────────────────────────────────────────────────────────
@o6_hand.on_init
def init(cfg):
    """Open the configured hand transport and seed the position-target cache."""
    global _hand
    hand = None
    try:
        conf = resolve_config(cfg or {})
        hand = _open_backend(conf)
        with _lock:
            _hand = hand
            _targets[:] = [0.0] * _NUM
        cur = hand.read_joint_pos()
        if len(cur) != _NUM:
            raise ValueError(f"expected {_NUM} axes, got {len(cur)} position values")
        with _lock:
            _targets[:] = list(cur)
        if conf["speed"] is not None:
            hand.set_speed(conf["speed"])
        if conf["torque"] is not None:
            hand.set_torque(conf["torque"])
    except Exception as exc:  # noqa: BLE001
        with _lock:
            if _hand is hand:
                _hand = None
        if hand is not None:
            try:
                hand.close()
            except Exception:  # noqa: BLE001
                pass
        return Err(f"open hand failed: {exc}")
    print(
        f"[linker_o6] ready: transport={conf['transport']} type={conf['hand_type']} "
        f"axes={_NUM}",
        flush=True,
    )
    return Ok()


@o6_hand.on_shutdown
def shutdown():
    """Release the transport handle."""
    global _hand
    with _lock:
        hand, _hand = _hand, None
    if hand is not None:
        try:
            hand.set_joint_pos([0.0] * _NUM)
            time.sleep(0.1)
        except Exception:  # noqa: BLE001 — best-effort open before closing
            pass
        try:
            hand.close()
        except Exception:  # noqa: BLE001
            pass
    return Ok()


def main() -> int:
    o6_hand.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
