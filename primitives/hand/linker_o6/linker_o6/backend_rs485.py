# SPDX-License-Identifier: MulanPSL-2.0
"""USB/serial RS485 backend for LinkerHand O6 over Modbus RTU (pymodbus).

Reads/writes go directly to the hand's Modbus registers; positions come from
input registers (FC 0x04) and commands are written as holding registers
(FC 0x10). Every motion writes three frames in order — speed, torque, target
angle — because the O6 clears its speed register after each move.
"""
from __future__ import annotations

import threading
import time

from pymodbus.client import ModbusSerialClient

from .protocol import (
    HAND_IDS,
    NUM_AXES,
    REG_ANGLE,
    REG_DOF,
    REG_FAULT,
    REG_SPEED,
    REG_TORQUE,
    limit_to_raw,
    pos_to_raw,
    raw_to_pos,
)

DEFAULT_SPEED_RAW = 200
DEFAULT_TORQUE_RAW = 200


class Rs485HandBackend:
    """Modbus RTU serial transport for the six-axis hand, normalized [0,1]."""

    _FRAME_GAP_S = 0.03
    _ATTEMPTS = 3
    _READ_TIMEOUT_S = 0.2

    def __init__(
        self,
        port: str,
        hand_type: str = "right",
        baudrate: int = 115200,
        slave_id: int | None = None,
        *,
        client=None,
        frame_gap_s: float | None = None,
    ) -> None:
        hand_type = hand_type.lower()
        if hand_type not in HAND_IDS:
            raise ValueError(f"hand_type must be right|left, got {hand_type!r}")
        self.port = port
        self.hand_type = hand_type
        self.baudrate = int(baudrate)
        self.slave_id = int(slave_id) if slave_id is not None else HAND_IDS[hand_type]
        if frame_gap_s is not None:
            self._FRAME_GAP_S = frame_gap_s
        self._lock = threading.RLock()
        self._last_ts = 0.0
        self._speed = [DEFAULT_SPEED_RAW / 255.0] * NUM_AXES
        self._torque = [DEFAULT_TORQUE_RAW / 255.0] * NUM_AXES
        if client is not None:
            self._client = client
        else:
            client = ModbusSerialClient(
                port=port, baudrate=self.baudrate, bytesize=8,
                parity="N", stopbits=1, timeout=self._READ_TIMEOUT_S,
            )
            if not client.connect():
                raise ConnectionError(f"open serial port {port!r} failed")
            self._client = client
        dof = self._read_regs(REG_DOF, 1)
        if dof is None or dof[0] != NUM_AXES:
            raise RuntimeError(f"hand DOF register returned {dof}, expected [{NUM_AXES}]")

    def _bus_free(self) -> None:
        elapsed = time.perf_counter() - self._last_ts
        if elapsed < self._FRAME_GAP_S:
            time.sleep(self._FRAME_GAP_S - elapsed)

    def _read_regs(self, addr: int, count: int, attempts: int | None = None):
        with self._lock:
            for _ in range(max(1, attempts or self._ATTEMPTS)):
                self._bus_free()
                try:
                    rsp = self._client.read_input_registers(
                        address=addr, count=count, device_id=self.slave_id
                    )
                    if not rsp.isError():
                        return [int(v) for v in rsp.registers]
                except Exception:  # noqa: BLE001
                    pass
                finally:
                    self._last_ts = time.perf_counter()
        return None

    def _write_regs(self, addr: int, values: list[int]) -> int:
        values = [int(v) for v in values]
        last_err = None
        with self._lock:
            for _ in range(self._ATTEMPTS):
                self._bus_free()
                try:
                    rsp = self._client.write_registers(
                        address=addr, values=values, device_id=self.slave_id
                    )
                    if not rsp.isError():
                        return 0
                    last_err = str(rsp)
                except Exception as exc:  # noqa: BLE001
                    last_err = str(exc)
                finally:
                    self._last_ts = time.perf_counter()
        raise RuntimeError(f"Modbus write failed addr={addr} values={values}: {last_err}")

    # ── reads ───────────────────────────────────────────────────────────────
    def read_joint_pos(self) -> list[float]:
        raw = self._read_regs(REG_ANGLE, NUM_AXES)
        if raw is None:
            raise TimeoutError("no Modbus reply for angle registers")
        if len(raw) < NUM_AXES:
            raise RuntimeError(f"angle reply has {len(raw)} registers, expected {NUM_AXES}")
        return [raw_to_pos(v) for v in raw[:NUM_AXES]]

    def read_faults(self) -> list[int]:
        raw = self._read_regs(REG_FAULT, NUM_AXES)
        if raw is None:
            raise TimeoutError("no Modbus reply for fault registers")
        if len(raw) < NUM_AXES:
            raise RuntimeError(f"fault reply has {len(raw)} registers, expected {NUM_AXES}")
        return raw[:NUM_AXES]

    # ── writes ──────────────────────────────────────────────────────────────
    def _check_norm(self, values, name: str) -> list[float]:
        out = [float(v) for v in values]
        if len(out) != NUM_AXES or not all(0.0 <= v <= 1.0 for v in out):
            raise ValueError(f"{name} must be {NUM_AXES} values in [0,1], got {values}")
        return out

    def set_joint_pos(self, positions) -> None:
        norm = self._check_norm(positions, "positions")
        with self._lock:
            # Order matters: speed -> torque -> target angle. The O6 clears its
            # speed register after each move, so speed precedes every move.
            self._write_regs(REG_SPEED, [limit_to_raw(v) for v in self._speed])
            self._write_regs(REG_TORQUE, [limit_to_raw(v) for v in self._torque])
            self._write_regs(REG_ANGLE, [pos_to_raw(v) for v in norm])

    def set_speed(self, speed) -> None:
        norm = self._check_norm(speed, "speed")
        with self._lock:
            self._speed = norm
            self._write_regs(REG_SPEED, [limit_to_raw(v) for v in norm])

    def get_speed(self) -> list[float]:
        with self._lock:
            return list(self._speed)

    def set_torque(self, torque) -> None:
        norm = self._check_norm(torque, "torque")
        with self._lock:
            self._torque = norm
            self._write_regs(REG_TORQUE, [limit_to_raw(v) for v in norm])

    def get_torque(self) -> list[float]:
        with self._lock:
            return list(self._torque)

    def close(self) -> None:
        with self._lock:
            try:
                self._client.close()
            except Exception:  # noqa: BLE001
                pass
