# SPDX-License-Identifier: MulanPSL-2.0
"""Minimal Modbus RTU client for the Inspire Robots RH56 dexterous hand.

The RH56 series exposes a Modbus RTU slave over USB serial (CH340, 115200 8N1,
default slave 1). Register addresses below are the *byte addresses* from the
vendor manual: the request address field is the manual address and the count
is the number of 16-bit registers starting there.
"""
from __future__ import annotations

import logging
import struct
import threading
import time

import serial


log = logging.getLogger("inspire_hand")


class ModbusError(IOError):
    """Raised when the hand does not answer or answers with an invalid frame."""


def crc16(data: bytes) -> int:
    """Modbus CRC16 (reflected polynomial 0xA001), initial value 0xFFFF."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def _with_crc(payload: bytes) -> bytes:
    return payload + struct.pack("<H", crc16(payload))


def _crc_ok(frame: bytes) -> bool:
    return len(frame) >= 4 and struct.unpack("<H", frame[-2:])[0] == crc16(frame[:-2])


class Rh56Modbus:
    """Thread-safe Modbus RTU register access for one RH56 hand."""

    # Byte addresses from the RH56 manual (verified on the local unit).
    REG_ANGLE_SET = 1486   # 6 shorts, 0..1000, -1 = hold
    REG_FORCE_SET = 1498   # 6 shorts, grams (0..1000)
    REG_SPEED_SET = 1522   # 6 shorts, 0..1000
    REG_ANGLE_ACT = 1546   # 6 shorts, current normalized angle 0..1000
    REG_ERROR = 1606       # 6 shorts, per-axis error bitfield

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        slave_id: int = 1,
        read_timeout_s: float = 0.5,
    ) -> None:
        self.slave_id = int(slave_id)
        self.read_timeout_s = float(read_timeout_s)
        self._lock = threading.Lock()
        self._ser = serial.Serial(
            port=port,
            baudrate=int(baudrate),
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
            write_timeout=self.read_timeout_s,
        )

    def close(self) -> None:
        with self._lock:
            try:
                self._ser.close()
            except Exception:  # noqa: BLE001 — keep shutdown resilient
                log.warning("failed to close serial port %s", self._ser.port, exc_info=True)

    # ── framing ─────────────────────────────────────────────────────────────
    def _find_frame(self, buf: bytearray, fc: int) -> bytes | None:
        """Extract one CRC-valid response frame for `fc` from `buf`.

        Returns the frame on success, None if more bytes are needed, or raises
        ModbusError on a CRC-valid Modbus exception frame.
        """
        start = 0
        while True:
            # Exception response: slave, fc|0x80, code, crc (5 bytes).
            exc_fc = fc | 0x80
            ei = buf.find(bytes((self.slave_id, exc_fc)), start)
            if ei >= 0 and len(buf) >= ei + 5:
                frame = bytes(buf[ei : ei + 5])
                if _crc_ok(frame):
                    raise ModbusError(
                        f"Modbus exception {frame[2]:#04x} for function {fc:#04x}"
                    )
            # Normal response.
            i = buf.find(bytes((self.slave_id, fc)), start)
            if i < 0:
                return None
            if fc == 0x03:
                if len(buf) < i + 3:
                    return None
                byte_count = buf[i + 2]
                total = i + 3 + byte_count + 2
                if len(buf) >= total:
                    frame = bytes(buf[i:total])
                    if _crc_ok(frame):
                        return frame
                    start = i + 1
                    continue
                return None
            # FC 0x10: fixed 8-byte echo.
            if len(buf) >= i + 8:
                frame = bytes(buf[i : i + 8])
                if _crc_ok(frame):
                    return frame
                start = i + 1
                continue
            return None

    def _read_frame(self, fc: int) -> bytes:
        deadline = time.monotonic() + self.read_timeout_s
        buf = bytearray()
        while time.monotonic() < deadline:
            waiting = self._ser.in_waiting
            chunk = self._ser.read(waiting if waiting else 1)
            if chunk:
                buf.extend(chunk)
            frame = self._find_frame(buf, fc)
            if frame is not None:
                return frame
            if len(buf) > 512:
                del buf[:256]
        raise ModbusError(
            f"no valid response for function {fc:#04x} within {self.read_timeout_s}s"
        )

    # ── transactions ────────────────────────────────────────────────────────
    def read_registers(self, addr: int, count: int = 6) -> list[int]:
        """Read `count` signed 16-bit registers starting at byte address `addr`."""
        if not 1 <= count <= 125:
            raise ValueError(f"register count out of range: {count}")
        payload = struct.pack(">BBHH", self.slave_id, 0x03, addr & 0xFFFF, count)
        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(_with_crc(payload))
            self._ser.flush()
            frame = self._read_frame(0x03)
        byte_count = frame[2]
        if byte_count != count * 2:
            raise ModbusError(
                f"unexpected byte count {byte_count} for {count} registers"
            )
        return list(struct.unpack(f">{count}h", frame[3 : 3 + byte_count]))

    def write_registers(self, addr: int, values: list[int]) -> None:
        """Write signed 16-bit `values` starting at byte address `addr` (FC 0x10)."""
        count = len(values)
        if not 1 <= count <= 123:
            raise ValueError(f"register count out of range: {count}")
        data = struct.pack(f">{count}h", *values)
        payload = (
            struct.pack(">BBHHB", self.slave_id, 0x10, addr & 0xFFFF, count, len(data))
            + data
        )
        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(_with_crc(payload))
            self._ser.flush()
            frame = self._read_frame(0x10)
        echo_addr, echo_count = struct.unpack(">HH", frame[2:6])
        if echo_addr != (addr & 0xFFFF) or echo_count != count:
            raise ModbusError(
                f"write echo mismatch: addr={echo_addr} count={echo_count}"
            )
