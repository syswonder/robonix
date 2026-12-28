# SPDX-License-Identifier: MulanPSL-2.0
"""O6 hand over the JAKA controller's end RS485 channel.

The controller's RS485 transport is exposed by another provider through the
consumer-side contract `robonix/primitive/jaka/rs485`. Reads are single
register polls (the controller's signal table is single-entry); writes are
raw Modbus RTU FC 0x10 frames passed through to the hand, paced in the
speed -> torque -> target-angle order the O6 needs.
"""
from __future__ import annotations

import json
import threading
import time

import grpc
from robonix_api import ATLAS, Kind, Transport

import jaka_pb2  # type: ignore[import-not-found]
import robonix_contracts_pb2_grpc as contracts_grpc  # type: ignore[import-not-found]

from .protocol import (
    HAND_IDS,
    NUM_AXES,
    REG_ANGLE,
    REG_FAULT,
    REG_SPEED,
    REG_TORQUE,
    build_fc10_frame,
    limit_to_raw,
    pos_to_raw,
    raw_to_pos,
)

JAKA_RS485_CONTRACT = "robonix/primitive/jaka/rs485"
SIG_INPUT = 4
DEFAULT_SPEED_RAW = 200
DEFAULT_TORQUE_RAW = 200

READ_RETRIES = 2
READ_WAIT_ADD_S = 0.1
READ_WAIT_UPDATE_S = 0.05
RPC_TIMEOUT_S = 5.0


class ArmBusyError(RuntimeError):
    """The JAKA controller/arm rejected the RS485 request as busy."""


def _parse_value(result) -> int | None:
    if isinstance(result, dict):
        value = result.get("value")
    else:
        value = result
    if value is None:
        return None
    return int(value)


class JakaRs485HandBackend:
    """RS485-via-JAKA-controller transport for the six-axis hand, [0,1] units."""

    def __init__(
        self,
        provider=None,
        arm_provider_id: str = "",
        hand_type: str = "right",
        rs485_chn: int = 1,
        baudrate: int = 115200,
        slave_id: int | None = None,
        *,
        rpc_client=None,
        frame_delay_s: float = 0.1,
    ) -> None:
        hand_type = hand_type.lower()
        if hand_type not in HAND_IDS:
            raise ValueError(f"hand_type must be right|left, got {hand_type!r}")
        self.hand_type = hand_type
        self.arm_provider_id = arm_provider_id
        self.rs485_chn = int(rs485_chn)
        self.baudrate = int(baudrate)
        self.slave_id = int(slave_id) if slave_id is not None else HAND_IDS[hand_type]
        self._frame_delay_s = float(frame_delay_s)
        self._lock = threading.RLock()
        self._speed = [DEFAULT_SPEED_RAW / 255.0] * NUM_AXES
        self._torque = [DEFAULT_TORQUE_RAW / 255.0] * NUM_AXES
        self._channel = None
        self._edge = None
        if rpc_client is not None:
            self._rpc = rpc_client
        else:
            cap = ATLAS.find_unique_capability(
                JAKA_RS485_CONTRACT,
                provider_id=arm_provider_id,
                transport=Transport.GRPC,
                provider_kind=Kind.PRIMITIVE,
            )
            self._edge = provider.connect_capability(cap, JAKA_RS485_CONTRACT, Transport.GRPC)
            self._channel = grpc.insecure_channel(self._edge.endpoint)
            self._rpc = contracts_grpc.RobonixPrimitiveJakaRs485Stub(self._channel)
        self._configure()

    # ── RPC helpers ─────────────────────────────────────────────────────────
    def _call(self, payload: dict) -> dict:
        request = jaka_pb2.Rs485_Request(request_json=json.dumps(payload))
        resp = self._rpc.Rs485(request, timeout=RPC_TIMEOUT_S)
        if not resp.ok:
            message = resp.message or "jaka rs485 rpc failed"
            if "BUSY" in message:
                raise ArmBusyError(message)
            raise RuntimeError(message)
        if not resp.result_json:
            return {}
        result = json.loads(resp.result_json)
        if isinstance(result, dict) and result.get("ok") is False:
            message = str(result.get("message", ""))
            if "BUSY" in message:
                raise ArmBusyError(message or "arm busy")
            raise RuntimeError(message or "jaka rs485 rpc failed")
        return result

    def _configure(self) -> None:
        self._call(
            {
                "op": "configure",
                "chn": self.rs485_chn,
                "slave_id": self.slave_id,
                "baudrate": self.baudrate,
            }
        )

    def _read_register(self, addr: int) -> int | None:
        result = self._call(
            {
                "op": "read_register",
                "addr": int(addr),
                "sig_type": SIG_INPUT,
                "retries": READ_RETRIES,
                "wait_add_s": READ_WAIT_ADD_S,
                "wait_update_s": READ_WAIT_UPDATE_S,
            }
        )
        return _parse_value(result)

    def _write_regs(self, addr: int, values: list[int]) -> None:
        frame = build_fc10_frame(self.slave_id, addr, values)
        self._call(
            {
                "op": "write",
                "payload_hex": frame.hex(),
            }
        )

    # ── reads ───────────────────────────────────────────────────────────────
    def read_joint_pos(self) -> list[float]:
        values = []
        for i in range(NUM_AXES):
            reg = REG_ANGLE + i
            value = self._read_register(reg)
            if value is None:
                raise TimeoutError(f"no reply for angle register {reg}")
            if value == 0:
                # A dropped answer reads back as 0, indistinguishable from a
                # fully flexed finger; re-read once to confirm a real zero.
                again = self._read_register(reg)
                if again is None:
                    raise TimeoutError(f"no confirmation reply for angle register {reg}")
                if again:
                    value = again
            values.append(value)
        return [raw_to_pos(v) for v in values]

    def read_faults(self) -> list[int]:
        values = []
        for i in range(NUM_AXES):
            reg = REG_FAULT + i
            value = self._read_register(reg)
            if value is None:
                raise TimeoutError(f"no reply for fault register {reg}")
            values.append(value)
        return values

    # ── writes ──────────────────────────────────────────────────────────────
    def _check_norm(self, values, name: str) -> list[float]:
        out = [float(v) for v in values]
        if len(out) != NUM_AXES or not all(0.0 <= v <= 1.0 for v in out):
            raise ValueError(f"{name} must be {NUM_AXES} values in [0,1], got {values}")
        return out

    def set_joint_pos(self, positions) -> None:
        norm = self._check_norm(positions, "positions")
        with self._lock:
            frames = [
                (REG_SPEED, [limit_to_raw(v) for v in self._speed]),
                (REG_TORQUE, [limit_to_raw(v) for v in self._torque]),
                (REG_ANGLE, [pos_to_raw(v) for v in norm]),
            ]
            for index, (addr, values) in enumerate(frames):
                self._write_regs(addr, values)
                if index < len(frames) - 1 and self._frame_delay_s > 0:
                    time.sleep(self._frame_delay_s)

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
        if self._channel is not None:
            try:
                self._channel.close()
            except Exception:  # noqa: BLE001
                pass
            self._channel = None
        if self._edge is not None:
            try:
                self._edge.close()
            except Exception:  # noqa: BLE001
                pass
            self._edge = None
