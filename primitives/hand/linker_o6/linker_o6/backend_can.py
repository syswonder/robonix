# SPDX-License-Identifier: MulanPSL-2.0
"""Direct SocketCAN backend for LinkerHand O6 / BeingBeyond D1 hands.

A single daemon receive thread keeps the latest reply payload per command
byte and bumps a per-command generation counter; each query waits for its own
fresh generation so a cached previous frame is never returned as a measurement.
"""
from __future__ import annotations

import threading
import time

import can

from .can_iface import ensure_can_up
from .protocol import (
    HAND_IDS,
    NUM_AXES,
    limit_to_raw,
    pos_to_raw,
    raw_to_limit,
    raw_to_pos,
)

CMD_POS = 0x01
CMD_TORQUE = 0x02
CMD_SPEED = 0x05
CMD_TEMP = 0x33
CMD_FAULT = 0x35
CMD_VERSION_64 = 0x64
CMD_VERSION_C2 = 0xC2
CMD_SERIAL_C0 = 0xC0

_STATE_REPLY_TIMEOUT_S = 0.25


class CanHandBackend:
    """CAN transport for the six-axis hand, normalized [0,1] units."""

    def __init__(
        self,
        hand_type: str = "right",
        can_iface_name: str = "can0",
        baudrate: int = 1_000_000,
        *,
        can_iface: str | None = None,
        bus=None,
    ) -> None:
        hand_type = hand_type.lower()
        if hand_type not in HAND_IDS:
            raise ValueError(f"hand_type must be right|left, got {hand_type!r}")
        self.hand_type = hand_type
        self.can_id = HAND_IDS[hand_type]
        iface = can_iface or can_iface_name
        self.can_iface = iface
        self.baudrate = int(baudrate)
        self._speed = [200 / 255.0] * NUM_AXES
        self._torque = [200 / 255.0] * NUM_AXES
        self._cond = threading.Condition()
        self._gen: dict[int, int] = {}
        self._data: dict[int, list[int]] = {}
        self.version = None
        self.serial_number = []
        self._running = True
        if bus is not None:
            self._bus = bus
        else:
            ensure_can_up(iface, self.baudrate)
            self._bus = can.interface.Bus(
                channel=iface, interface="socketcan", bitrate=self.baudrate
            )
        self._thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._thread.start()

    # ── receive path ────────────────────────────────────────────────────────
    def _receive_loop(self) -> None:
        while self._running:
            try:
                msg = self._bus.recv(timeout=0.2)
            except Exception:  # noqa: BLE001 — keep the thread alive
                continue
            if msg is None:
                continue
            if msg.arbitration_id != self.can_id or len(msg.data) < 2:
                continue
            data = list(msg.data)
            cmd = data[0]
            payload = data[1:]
            with self._cond:
                if cmd in (CMD_VERSION_64, CMD_VERSION_C2):
                    self.version = payload
                elif cmd == CMD_SERIAL_C0:
                    self.serial_number += payload
                else:
                    self._data[cmd] = payload
                    self._gen[cmd] = self._gen.get(cmd, 0) + 1
                    self._cond.notify_all()

    # ── send / query ────────────────────────────────────────────────────────
    def _send(self, cmd: int, values=()) -> None:
        data = [int(cmd)] + [int(v) & 0xFF for v in values]
        msg = can.Message(arbitration_id=self.can_id, data=data, is_extended_id=False)
        self._bus.send(msg)

    def _query(self, cmd: int, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[int]:
        with self._cond:
            gen_before = self._gen.get(cmd, 0)
            self._send(cmd)
            ok = self._cond.wait_for(
                lambda: self._gen.get(cmd, 0) > gen_before, timeout=timeout
            )
            if not ok:
                raise TimeoutError(f"no fresh CAN reply for 0x{cmd:02x} within {timeout:.3f}s")
            payload = list(self._data[cmd])
        if len(payload) < NUM_AXES:
            raise ValueError(f"reply 0x{cmd:02x} has {len(payload)} values, expected {NUM_AXES}")
        return payload[:NUM_AXES]

    # ── positions ───────────────────────────────────────────────────────────
    def read_joint_pos(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[float]:
        raw = self._query(CMD_POS, timeout=timeout)
        return [raw_to_pos(v) for v in raw]

    def set_joint_pos(self, positions) -> None:
        if len(positions) != NUM_AXES:
            raise ValueError(f"expected {NUM_AXES} axis values, got {len(positions)}")
        self._send(CMD_POS, [pos_to_raw(float(v)) for v in positions])

    # ── faults ──────────────────────────────────────────────────────────────
    def read_faults(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[int]:
        raw = self._query(CMD_FAULT, timeout=timeout)
        return [int(v) for v in raw]

    # ── speed / torque limits ───────────────────────────────────────────────
    def set_speed(self, speed) -> None:
        if len(speed) != NUM_AXES:
            raise ValueError(f"expected {NUM_AXES} speed values, got {len(speed)}")
        self._speed = [float(v) for v in speed]
        self._send(CMD_SPEED, [limit_to_raw(float(v)) for v in speed])

    def get_speed(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[float]:
        try:
            raw = self._query(CMD_SPEED, timeout=timeout)
        except TimeoutError:
            # Some firmware revisions do not answer 0x05 queries; fall back to
            # the persistent limits so partial limit updates still work.
            return list(self._speed)
        return [raw_to_limit(v) for v in raw]

    def set_torque(self, torque) -> None:
        if len(torque) != NUM_AXES:
            raise ValueError(f"expected {NUM_AXES} torque values, got {len(torque)}")
        self._torque = [float(v) for v in torque]
        self._send(CMD_TORQUE, [limit_to_raw(float(v)) for v in torque])

    def get_torque(self, timeout: float = _STATE_REPLY_TIMEOUT_S) -> list[float]:
        try:
            raw = self._query(CMD_TORQUE, timeout=timeout)
        except TimeoutError:
            return list(self._torque)
        return [raw_to_limit(v) for v in raw]

    # ── diagnostics / teardown ──────────────────────────────────────────────
    @property
    def firmware_version(self):
        try:
            with self._cond:
                gen_before = self._gen.get(CMD_VERSION_64, 0) + self._gen.get(CMD_VERSION_C2, 0)
            self._send(CMD_VERSION_64)
            deadline = time.monotonic() + 0.1
            while time.monotonic() < deadline:
                if self.version is not None:
                    return self.version
                time.sleep(0.01)
        except Exception:  # noqa: BLE001 — informational only
            pass
        return self.version

    def close(self) -> None:
        self._running = False
        try:
            self._bus.shutdown()
        except Exception:  # noqa: BLE001
            pass
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
