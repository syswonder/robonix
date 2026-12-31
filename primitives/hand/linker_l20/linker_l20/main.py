# SPDX-License-Identifier: MulanPSL-2.0
"""LinkerHand L20 primitive: robonix/primitive/hand/* contracts over gRPC.

Sixteen control axes (see protocol.AXES), normalized [0,1]: position 1 =
flexed/contracted, speed/torque 1 = max. One package serves both hand sides;
the instance config `side` selects left or right and the SDK verifies it on
open. Finger-level calls map each (finger, type) to its axes through
protocol.FINGER_GROUPS. state_joint / state_finger stream the latest cached
positions published by a background poller; consumers read the axis layout
from `info`.
"""
from __future__ import annotations

import logging
import math
import os
import threading
import time

from robonix_api import Err, Ok, Primitive

from .protocol import (
    AXES,
    AXIS_NAMES,
    FINGER_GROUPS,
    NUM_AXES,
    decode_faults,
)

log = logging.getLogger("linker_l20")

l20_hand = Primitive(
    id=os.environ.get("RBNX_INSTANCE_NAME", "l20_hand"),
    namespace="robonix/primitive/hand",
)

import hand_pb2  # type: ignore[import-not-found]  # noqa: E402

_NAMES = list(AXIS_NAMES)
_NAME2IDX = {name: i for i, name in enumerate(_NAMES)}
_NUM = NUM_AXES
_FINGERS = tuple(dict.fromkeys(a[1] for a in AXES))
# (finger, type, axis indices) groups in axis-table order, for state_finger.
_FINGER_PAIRS = [(key[0], key[1], tuple(idxs)) for key, idxs in FINGER_GROUPS.items()]

assert [a[0] for a in AXES] == _NAMES

# get_state motion sampling: two fresh position replies at least this much
# time apart; one firmware step is 1/255, so half a step counts as motion.
_MOTION_WINDOW_S = 0.10
_MOTION_EPS = 0.5 / 255.0

_FIXED_BAUDRATE = 1_000_000
_DEFAULT_PUBLISH_RATE_HZ = 10.0
_MIN_PUBLISH_RATE_HZ = 0.1


class StateCache:
    """Latest normalized position snapshot shared by poller and streams."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._values: list[float] | None = None
        self._seq = 0
        # Bumped by wake()/reset() so wait_next() returns promptly even when
        # no new snapshot changes _seq.
        self._wake_seq = 0

    def publish(self, values) -> None:
        with self._cond:
            self._values = [float(v) for v in values]
            self._seq += 1
            self._cond.notify_all()

    def latest(self, timeout: float = 1.0) -> tuple[int, list[float] | None]:
        with self._cond:
            if self._values is None:
                self._cond.wait(timeout)
            if self._values is None:
                return self._seq, None
            return self._seq, list(self._values)

    def wait_next(
        self, after_seq: int, timeout: float
    ) -> tuple[int, list[float] | None]:
        with self._cond:
            wake_seq = self._wake_seq
            if self._seq <= after_seq:
                self._cond.wait_for(
                    lambda: self._seq > after_seq or self._wake_seq != wake_seq,
                    timeout=timeout,
                )
            if self._values is None:
                return self._seq, None
            return self._seq, list(self._values)

    def reset(self) -> None:
        """Drop the cached snapshot so a re-init never serves a stale one."""
        with self._cond:
            self._values = None
            self._seq = 0
            self._wake_seq += 1
            self._cond.notify_all()

    def wake(self) -> None:
        """Wake blocked waiters (used by shutdown so streams can exit)."""
        with self._cond:
            self._wake_seq += 1
            self._cond.notify_all()


# ── shared state ──────────────────────────────────────────────────────────────
_hand = None
_lock = threading.Lock()
# Last commanded position target (16-vector, [0,1]); unlisted axes hold it.
_targets = [0.0] * _NUM
_state = StateCache()
_poll_stop = threading.Event()
_poll_thread: threading.Thread | None = None
_publish_rate_hz = _DEFAULT_PUBLISH_RATE_HZ


# ── helpers ───────────────────────────────────────────────────────────────────
def _valid_value(val) -> bool:
    return math.isfinite(val) and 0.0 <= val <= 1.0


def _overlay(base, items):
    """Overlay named axes onto a copy of `base`; reject invalid requests."""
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
        if not _valid_value(val):
            return None, f"value out of range [0,1] for {name!r}: {val}"
        out[_NAME2IDX[name]] = float(val)
    return out, None


def _overlay_fingers(base, items):
    """Overlay (finger, type) pairs onto a copy of `base`, one value per group."""
    if len(items) == 0:
        return None, "empty request: no fingers listed"
    out = list(base)
    seen = set()
    for it in items:
        finger = it.finger
        typ = it.type
        val = it.value
        if finger not in _FINGERS:
            return None, f"unknown finger: {finger!r} (known: {list(_FINGERS)})"
        key = (finger, typ)
        if key not in FINGER_GROUPS:
            return None, f"unknown finger/type pair: {key!r} (known: {list(FINGER_GROUPS)})"
        if key in seen:
            return None, f"duplicate finger/type pair: {key!r}"
        seen.add(key)
        if not _valid_value(val):
            return None, f"value out of range [0,1] for {key!r}: {val}"
        for idx in FINGER_GROUPS[key]:
            out[idx] = float(val)
    return out, None


def _normalize_limit(values) -> list[float]:
    vals = [float(v) for v in values]
    if len(vals) != _NUM:
        raise ValueError(f"expected {_NUM} limit values, got {len(vals)}")
    if any(v > 1.0 for v in vals):
        vals = [v / 255.0 for v in vals]
    out = []
    for v in vals:
        if not _valid_value(v):
            raise ValueError(f"limit value out of range [0,1]: {v}")
        out.append(v)
    return out


def resolve_config(cfg) -> dict:
    """Resolve connection settings from config + env vars."""
    cfg = cfg or {}
    side = str(
        cfg.get("side") or os.environ.get("L20_HAND_SIDE") or "right"
    ).lower()
    if side not in ("left", "right"):
        raise ValueError(f"side must be left|right, got {side!r}")
    can_iface = str(
        cfg.get("can_iface") or os.environ.get("L20_HAND_CAN") or "can0"
    )
    baud_raw = cfg.get("baudrate")
    if baud_raw is None:
        baud_raw = os.environ.get("L20_HAND_BAUD")
    baudrate = _FIXED_BAUDRATE if baud_raw in (None, "") else int(baud_raw)
    if baudrate != _FIXED_BAUDRATE:
        raise ValueError(
            f"L20 classic CAN is fixed at {_FIXED_BAUDRATE} bps, got {baudrate}"
        )
    rate = cfg.get("publish_rate_hz")
    rate = _DEFAULT_PUBLISH_RATE_HZ if rate is None else float(rate)
    if not math.isfinite(rate) or rate < _MIN_PUBLISH_RATE_HZ:
        raise ValueError(
            f"publish_rate_hz must be a finite number >= {_MIN_PUBLISH_RATE_HZ}, got {rate!r}"
        )
    return {
        "side": side,
        "can_iface": can_iface,
        "baudrate": baudrate,
        "publish_rate_hz": rate,
        "speed": _normalize_limit(cfg["speed"]) if cfg.get("speed") is not None else None,
        "torque": _normalize_limit(cfg["torque"]) if cfg.get("torque") is not None else None,
    }


def _open_backend(conf: dict):
    from .backend_sdk import SdkHandBackend

    return SdkHandBackend(
        side=conf["side"],
        can_iface=conf["can_iface"],
        baudrate=conf["baudrate"],
    )


# ── state polling ─────────────────────────────────────────────────────────────
def _stream_timeout() -> float:
    return min(1.0, 2.0 / _publish_rate_hz)


def _start_polling(hand, rate_hz: float) -> None:
    global _poll_thread
    _poll_stop.clear()
    period = 1.0 / rate_hz

    def _loop() -> None:
        next_t = time.monotonic()
        errors = 0
        while not _poll_stop.is_set():
            try:
                values = hand.read_joint_pos()
                if len(values) != _NUM:
                    raise ValueError(
                        f"expected {_NUM} axes, got {len(values)} position values"
                    )
                _state.publish(values)
                if errors:
                    log.info("state poll recovered after %d error(s)", errors)
                    errors = 0
            except Exception as exc:  # noqa: BLE001 — keep streaming
                errors += 1
                if errors in (1, 10) or errors % 100 == 0:
                    log.warning(
                        "state poll failed (%d consecutive): %s", errors, exc
                    )
            next_t += period
            delay = next_t - time.monotonic()
            if delay < 0:
                next_t = time.monotonic()
                delay = 0.0
            _poll_stop.wait(delay)

    _poll_thread = threading.Thread(
        target=_loop, name="linker-l20-poll", daemon=True
    )
    _poll_thread.start()


def _stop_polling() -> None:
    global _poll_thread
    thread, _poll_thread = _poll_thread, None
    if thread is None:
        return
    _poll_stop.set()
    thread.join(timeout=2.0)


# ── gRPC handlers ─────────────────────────────────────────────────────────────
@l20_hand.grpc("robonix/primitive/hand/info")
def info(request, context):
    """Query the hand's control-axis layout (16 axes, self-describing)."""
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


@l20_hand.grpc("robonix/primitive/hand/move_joint")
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


@l20_hand.grpc("robonix/primitive/hand/move_finger")
def move_finger(request, context):
    """Set finger positions by (finger, type) (normalized [0,1])."""
    _ = context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.MoveFinger_Response(ok=False, message="hand not initialized")
        new, err = _overlay_fingers(_targets, request.targets)
        if err:
            return hand_pb2.MoveFinger_Response(ok=False, message=err)
        try:
            hand.set_joint_pos(new)
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.MoveFinger_Response(ok=False, message=f"set_joint_pos failed: {exc}")
        _targets[:] = new
    return hand_pb2.MoveFinger_Response(ok=True, message="")


@l20_hand.grpc("robonix/primitive/hand/set_joint_speed_limits")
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


@l20_hand.grpc("robonix/primitive/hand/set_joint_torque_limits")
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


@l20_hand.grpc("robonix/primitive/hand/set_finger_speed_limits")
def set_finger_speed_limits(request, context):
    """Set per-finger speed limit by (finger, type) (normalized [0,1])."""
    _ = context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.SetFingerSpeedLimits_Response(ok=False, message="hand not initialized")
        try:
            cur = hand.get_speed()
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetFingerSpeedLimits_Response(ok=False, message=f"read speed failed: {exc}")
        new, err = _overlay_fingers(cur, request.limits)
        if err:
            return hand_pb2.SetFingerSpeedLimits_Response(ok=False, message=err)
        try:
            hand.set_speed(new)
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetFingerSpeedLimits_Response(ok=False, message=f"set_speed failed: {exc}")
    return hand_pb2.SetFingerSpeedLimits_Response(ok=True, message="")


@l20_hand.grpc("robonix/primitive/hand/set_finger_torque_limits")
def set_finger_torque_limits(request, context):
    """Set per-finger torque limit by (finger, type) (normalized [0,1])."""
    _ = context
    with _lock:
        hand = _hand
        if hand is None:
            return hand_pb2.SetFingerTorqueLimits_Response(ok=False, message="hand not initialized")
        try:
            cur = hand.get_torque()
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetFingerTorqueLimits_Response(ok=False, message=f"read torque failed: {exc}")
        new, err = _overlay_fingers(cur, request.limits)
        if err:
            return hand_pb2.SetFingerTorqueLimits_Response(ok=False, message=err)
        try:
            hand.set_torque(new)
        except Exception as exc:  # noqa: BLE001
            return hand_pb2.SetFingerTorqueLimits_Response(ok=False, message=f"set_torque failed: {exc}")
    return hand_pb2.SetFingerTorqueLimits_Response(ok=True, message="")


@l20_hand.grpc("robonix/primitive/hand/get_state")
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


@l20_hand.grpc("robonix/primitive/hand/state_joint")
def state_joint(request, context):
    """Stream current per-axis positions at the poll rate."""
    _ = request
    if _hand is None:
        return
    after = -1
    timeout = _stream_timeout()
    while context.is_active() and _hand is not None:
        seq, values = _state.wait_next(after, timeout)
        if _hand is None:
            return
        if values is None or seq == after:
            continue
        after = seq
        yield hand_pb2.JointState(
            joints=[
                hand_pb2.JointValue(name=name, value=float(value))
                for name, value in zip(_NAMES, values)
            ]
        )


@l20_hand.grpc("robonix/primitive/hand/state_finger")
def state_finger(request, context):
    """Stream current per-finger positions at the poll rate."""
    _ = request
    if _hand is None:
        return
    after = -1
    timeout = _stream_timeout()
    while context.is_active() and _hand is not None:
        seq, values = _state.wait_next(after, timeout)
        if _hand is None:
            return
        if values is None or seq == after:
            continue
        after = seq
        fingers = []
        for finger, ftype, indices in _FINGER_PAIRS:
            value = sum(values[i] for i in indices) / len(indices)
            fingers.append(
                hand_pb2.FingerValue(finger=finger, type=ftype, value=float(value))
            )
        yield hand_pb2.FingerState(fingers=fingers)


# ── lifecycle ─────────────────────────────────────────────────────────────────
@l20_hand.on_init
def init(cfg):
    """Open the configured hand, seed targets, and start state polling (read-only)."""
    global _hand, _publish_rate_hz
    hand = None
    try:
        conf = resolve_config(cfg or {})
        hand = _open_backend(conf)
        # Finish all startup I/O on the private handle before publishing it:
        # a concurrent move_joint / move_finger must never see `_hand` with
        # unseeded targets or before the startup limits are applied.
        cur = hand.read_joint_pos()
        if len(cur) != _NUM:
            raise ValueError(f"expected {_NUM} axes, got {len(cur)} position values")
        if conf["speed"] is not None:
            hand.set_speed(conf["speed"])
        if conf["torque"] is not None:
            hand.set_torque(conf["torque"])
        _state.reset()
        with _lock:
            _publish_rate_hz = conf["publish_rate_hz"]
            _targets[:] = list(cur)
            _hand = hand
        _start_polling(hand, conf["publish_rate_hz"])
    except Exception as exc:  # noqa: BLE001
        _stop_polling()
        with _lock:
            if _hand is hand:
                _hand = None
        _state.wake()
        if hand is not None:
            try:
                hand.close()
            except Exception:  # noqa: BLE001
                pass
        return Err(f"open hand failed: {exc}")
    print(
        f"[linker_l20] ready: side={conf['side']} can_iface={conf['can_iface']} "
        f"axes={_NUM} poll_hz={conf['publish_rate_hz']} info={hand.device_info()}",
        flush=True,
    )
    return Ok()


@l20_hand.on_shutdown
def shutdown():
    """Stop polling and release the SDK session. No position command is sent:
    the hand holds its last target on the device side."""
    global _hand
    with _lock:
        hand, _hand = _hand, None
    _state.wake()
    _stop_polling()
    if hand is not None:
        try:
            hand.close()
        except Exception:  # noqa: BLE001
            pass
    return Ok()


def main() -> int:
    l20_hand.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
