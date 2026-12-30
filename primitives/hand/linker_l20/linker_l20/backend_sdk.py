# SPDX-License-Identifier: MulanPSL-2.0
"""LinkerHand L20 backend over the official linkerbot-hand SDK (classic CAN).

The SDK owns CAN discovery, framing, and device identity verification; this
adapter converts between the normalized [0,1] axis units and the SDK's raw
0..255 vectors, and turns rejected/superseded commands into errors.
"""
from __future__ import annotations

import logging
import threading

from . import protocol
from .can_iface import DEFAULT_BITRATE, ensure_can_up

log = logging.getLogger("linker_l20")

_STATE_REPLY_TIMEOUT_S = 0.5
_VALID_SIDES = ("left", "right")
# CommandStage values that mean the command was accepted by the device
# (DISPATCHED when the protocol has no matcher acknowledgement, ACKNOWLEDGED
# when it does). Anything else — a timeout, FAILED/SUPERSEDED, or a stage this
# adapter does not know — is an error, never a silent success.
_SUCCESS_STAGES = ("dispatched", "acknowledged")
_FAILED_STAGES = ("failed", "superseded")


class SdkHandBackend:
    """Hand backend speaking the linkerbot-hand SDK, normalized [0,1] units."""

    def __init__(
        self,
        side: str = "right",
        can_iface: str = "can0",
        baudrate: int = DEFAULT_BITRATE,
        *,
        device=None,
        cmd_timeout: float = 1.0,
    ) -> None:
        side = str(side).lower()
        if side not in _VALID_SIDES:
            raise ValueError(f"side must be left|right, got {side!r}")
        if int(baudrate) != DEFAULT_BITRATE:
            raise ValueError(
                f"L20 classic CAN is fixed at {DEFAULT_BITRATE} bps, got {baudrate}"
            )
        if side != "right":
            log.warning(
                "side=%s: axis polarity is only calibrated on a right L20 "
                "(firmware 1.0.18); verify motion directions before commanding "
                "a left hand",
                side,
            )
        self.side = side
        self.can_iface = can_iface
        self.baudrate = int(baudrate)
        self._cmd_timeout = float(cmd_timeout)
        # Serialize CAN request/reply transactions: the state poller thread
        # and gRPC handlers share the one SDK device session.
        self._io_lock = threading.Lock()
        # L20 has no configured-limit readback (its speed/current queries
        # return live values), so partial limit updates overlay this cache.
        self._speed = [200 / 255.0] * protocol.NUM_AXES
        self._torque = [200 / 255.0] * protocol.NUM_AXES
        if device is not None:
            self._device = device
            return
        ensure_can_up(can_iface, self.baudrate)
        from linkerbot_hand import HandDevice
        from linkerbot_transport.can import CANTransport

        dev = HandDevice(model="L20", side=side, transport=CANTransport(can_iface))
        dev.open()
        self._device = dev

    # ── send path ───────────────────────────────────────────────────────────
    def _submit(self, submit, values, what: str) -> None:
        handle = submit([int(v) for v in values])
        try:
            stage = handle.wait(timeout=self._cmd_timeout)
        except TimeoutError as exc:
            raise RuntimeError(
                f"{what} timed out after {self._cmd_timeout:g}s: {exc}"
            ) from exc
        stage = getattr(stage, "value", str(stage))
        if stage in _SUCCESS_STAGES:
            return
        err = getattr(handle, "error", None)
        if stage in _FAILED_STAGES:
            raise RuntimeError(f"{what} {stage}: {err}")
        raise RuntimeError(f"{what} ended in unexpected stage {stage!r}: {err}")

    def _check_len(self, values, what: str) -> None:
        if len(values) != protocol.NUM_AXES:
            raise ValueError(
                f"expected {protocol.NUM_AXES} {what} values, got {len(values)}"
            )

    # ── positions ───────────────────────────────────────────────────────────
    def read_joint_pos(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[float]:
        with self._io_lock:
            raw = self._device.get_angles(timeout=timeout).raw
        self._check_len(raw, "position")
        return [protocol.raw_to_pos(i, float(v)) for i, v in enumerate(raw)]

    def set_joint_pos(self, positions) -> None:
        self._check_len(positions, "axis")
        raw = [protocol.pos_to_raw(i, float(v)) for i, v in enumerate(positions)]
        with self._io_lock:
            self._submit(self._device.set_angles, raw, "set_angles")

    # ── faults ──────────────────────────────────────────────────────────────
    def read_faults(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[tuple[str, ...]]:
        with self._io_lock:
            statuses = self._device.get_faults(timeout=timeout).fault_statuses
        self._check_len(statuses, "fault")
        return [tuple(str(c) for c in codes) for codes in statuses]

    # ── speed / torque limits ───────────────────────────────────────────────
    def set_speed(self, speed) -> None:
        self._check_len(speed, "speed")
        raw = [protocol.limit_to_raw(float(v)) for v in speed]
        with self._io_lock:
            self._submit(self._device.set_speeds, raw, "set_speeds")
            self._speed = [float(v) for v in speed]

    def get_speed(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[float]:
        _ = timeout
        with self._io_lock:
            return list(self._speed)

    def set_torque(self, torque) -> None:
        self._check_len(torque, "torque")
        raw = [protocol.limit_to_raw(float(v)) for v in torque]
        with self._io_lock:
            self._submit(self._device.set_current_limits, raw, "set_current_limits")
            self._torque = [float(v) for v in torque]

    def get_torque(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[float]:
        _ = timeout
        with self._io_lock:
            return list(self._torque)

    # ── diagnostics / teardown ──────────────────────────────────────────────
    def device_info(self) -> str:
        try:
            with self._io_lock:
                info = self._device.get_device_info(timeout=1.0)
        except Exception:  # noqa: BLE001 — informational only
            return "unknown"
        return (
            f"{info.model}/{info.side} serial={info.serial_number} "
            f"fw={info.firmware_version}"
        )

    def close(self) -> None:
        with self._io_lock:
            try:
                self._device.close()
            except Exception:  # noqa: BLE001
                pass
