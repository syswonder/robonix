"""CASS PLC - AA55 binary frame protocol codec (single authoritative implementation).

Corresponds to the PLC-side POU: ``POUS/TcpServer.XML`` (CASS / MatrixControl, HDIC_X86STMotion).


--------------------------------------------------------------------------
Frame format (all little-endian)
--------------------------------------------------------------------------

    Request   AA 55 | CMD | LEN(2) | SEQ | PAYLOAD | CRC(2)
    Response  AA 55 | 80  | LEN(2) | SEQ | PAYLOAD | CRC(2)

    LEN      payload length in bytes, excluding the 6-byte header and 2-byte CRC;
             total frame = 8 + LEN
    CRC      CRC16-Modbus (initial value 0xFFFF, reflected polynomial 0xA001)
             covers CMD..PAYLOAD, i.e. [2 .. 5+LEN], low byte first
    SEQ      incremented by the client, echoed back unchanged by the PLC

--------------------------------------------------------------------------
Command table (request PAYLOAD)
--------------------------------------------------------------------------

    CMD   Name        PAYLOAD                       LEN     Total frame
    0x00  PING        empty                         0       8
    0x01  POWER_ON    empty                         0       8
    0x02  POWER_OFF   empty                         0       8
    0x03  HOME        empty                         0       8
    0x04  MOVE        TYPE(1) SYS(1) coords(N×int32) 2+N×4  10+N×4
    0x05  READ_POS    TYPE(1) SYS(1)                2       10
    0x0A  CLOSE       empty                         0       8

    TYPE     0 = 3D XYZ, 1 = 6D XYZRxRyRz
             must equal the PLC-side ARM1_tsCoordType (1 in this project), otherwise status=1
    SYS      0 = ACS joint angles, 1 = MCS Cartesian pose
    coords   little-endian int32, value = actual value × 1000
             under MCS, XYZ is in mm and RXRYRZ in deg; under ACS all values are in deg

--------------------------------------------------------------------------
Response PAYLOAD (CMD is always 0x80)
--------------------------------------------------------------------------

    status(1) | err(2,LE) | busy(1) | [N×int32]

    status   0 success  1 bad argument  2 motion error  3 unknown command  4 not ready  5 timeout
    err      error detail (motion block's ErrorID), 0 on success
    busy     always 0 (synchronous model; the action has completed when the ACK is sent)
    coords   present only on successful READ_POS, encoded like the request

--------------------------------------------------------------------------
Consequences of the synchronous model (implemented in the client layer; facts recorded here)
--------------------------------------------------------------------------

  - ACK is sent only **after** the action completes: MOVE waits for arrival, HOME for homing,
    POWER_* for enable completion
  - the PLC does not read new frames during motion: a PING sent during MOVE gets no reply
  - the PLC is single-session: it serves only one connection at a time
  - no STOP, no speed field, no busy status reporting
  - firmware wait limits: POWER_* 20 s (tsWaitPwr=20000@1ms),
    HOME/MOVE 120 s (tsWaitMov=120000@1ms), timeout returns status=5
"""

from __future__ import annotations

import struct
from collections.abc import Sequence

# ---------------------------------------------------------------------------
# Frame constants
# ---------------------------------------------------------------------------
SOF = bytes([0xAA, 0x55])
HEADER_LEN = 6
CRC_LEN = 2
FRAME_OVERHEAD = HEADER_LEN + CRC_LEN          # 8
MAX_PAYLOAD = 512                              # PLC drops frames with LEN > 512 and resyncs

# Fixed-point coordinate scale: int32 stores "actual value × 1000".
POS_SCALE = 1000.0
_INT32_MIN = -2147483648
_INT32_MAX = 2147483647

# Public description of the encoding constraint (for callers and logs)
FIXED_NOTE = "Positions are always little-endian int32, value = actual value × 1000 (0.001 resolution, not IEEE754)"

# ---------------------------------------------------------------------------
# Command codes
# ---------------------------------------------------------------------------
CMD_PING = 0x00
CMD_POWER_ON = 0x01
CMD_POWER_OFF = 0x02
CMD_HOME = 0x03
CMD_MOVE = 0x04
CMD_READ_POS = 0x05
CMD_CLOSE = 0x0A
CMD_ACK = 0x80

_CMD_NAMES = {
    CMD_PING: "PING",
    CMD_POWER_ON: "POWER_ON",
    CMD_POWER_OFF: "POWER_OFF",
    CMD_HOME: "HOME",
    CMD_MOVE: "MOVE",
    CMD_READ_POS: "READ_POS",
    CMD_CLOSE: "CLOSE",
    CMD_ACK: "ACK",
}

# ---------------------------------------------------------------------------
# ACK status
# ---------------------------------------------------------------------------
STATUS_OK = 0
STATUS_BAD_ARG = 1
STATUS_MOTION_ERROR = 2
STATUS_UNKNOWN_CMD = 3
STATUS_NOT_READY = 4
STATUS_TIMEOUT = 5

STATUS_TEXT = {
    STATUS_OK: "OK",
    STATUS_BAD_ARG: "bad argument",
    STATUS_MOTION_ERROR: "motion error",
    STATUS_UNKNOWN_CMD: "unknown command",
    STATUS_NOT_READY: "not ready (not powered / invalid position)",
    STATUS_TIMEOUT: "timeout",
}

# Legacy aliases. Note: the old interface called status=1 "busy", while in the
# firmware 1 means bad argument; new code should use STATUS_BAD_ARG / STATUS_MOTION_ERROR.
STATUS_BUSY = STATUS_BAD_ARG
STATUS_ERROR = STATUS_MOTION_ERROR

# ---------------------------------------------------------------------------
# Coordinate type / coordinate system
# ---------------------------------------------------------------------------
COORD_TYPE_XYZ = 0x00
COORD_TYPE_XYZ_RX_RY_RZ = 0x01
COORD_TYPE_DIM = {
    COORD_TYPE_XYZ: 3,
    COORD_TYPE_XYZ_RX_RY_RZ: 6,
}

COORD_SYSTEM_ACS = 0x00
COORD_SYSTEM_MCS = 0x01
COORD_SYSTEM_VALUES = (COORD_SYSTEM_ACS, COORD_SYSTEM_MCS)


def cmd_name(cmd: int) -> str:
    return _CMD_NAMES.get(cmd, "UNKNOWN(0x%02X)" % (cmd & 0xFF))


def status_text(status: int) -> str:
    return STATUS_TEXT.get(status, "status=%d" % status)


# ---------------------------------------------------------------------------
# CRC16-Modbus
# ---------------------------------------------------------------------------
def crc16_modbus(data: bytes) -> int:
    """CRC16-Modbus: initial value 0xFFFF, polynomial 0xA001 (reflected)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


# ---------------------------------------------------------------------------
# Frame building
# ---------------------------------------------------------------------------
def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    """Assemble one request frame. CRC covers CMD..PAYLOAD, i.e. [2 .. 5+LEN]."""
    if not 0 <= cmd <= 0xFF:
        raise ValueError("cmd out of range: %r" % cmd)
    if not 0 <= seq <= 0xFF:
        raise ValueError("seq out of range: %r" % seq)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long: %d > %d" % (len(payload), MAX_PAYLOAD))
    body = bytes([cmd]) + struct.pack("<H", len(payload)) + bytes([seq]) + payload
    return SOF + body + struct.pack("<H", crc16_modbus(body))


# ---------------------------------------------------------------------------
# Frame splitting
# ---------------------------------------------------------------------------
class FrameSplitter:
    """Split a TCP byte stream into frames.

    Unlike the old ``parse_frame``: **never raises**. A wrong SOF offset,
    out-of-range LEN, or CRC error simply discards a few bytes, resyncs, and
    keeps splitting - matching the PLC's state 30 behavior (the firmware also
    searches the stream for the next SOF). One garbled frame therefore does not
    invalidate the whole session.

    A valid frame may still not be the reply to the current request (non-ACK,
    wrong SEQ); callers filter by cmd / seq, not here.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._ready: list[bytes] = []   # complete frames cut out and waiting for the caller
        self.discarded = 0              # total discarded bad bytes (for diagnostics)

    def reset(self) -> None:
        self._buf.clear()
        self._ready.clear()

    @property
    def pending(self) -> int:
        return len(self._buf) + len(self._ready)

    def drain(self) -> list[bytes]:
        """Take all frames cut out so far."""
        frames, self._ready = self._ready, []
        return frames

    def feed(self, data: bytes) -> list[bytes]:
        """Feed newly received bytes; return the complete **raw frames** cut out this time (with SOF and CRC).

        A partial packet stays in the internal buffer for the next ``feed``;
        frames already cut out but not collected by the caller remain in the
        internal queue and can be retrieved with ``drain()``.
        """
        if data:
            self._buf += data
        new_frames: list[bytes] = []
        buf = self._buf
        while True:
            idx = buf.find(SOF)
            if idx < 0:
                # No frame header: keep only a trailing 0xAA that may be half an SOF.
                keep = 1 if buf.endswith(SOF[:1]) else 0
                self.discarded += len(buf) - keep
                if keep:
                    del buf[:-keep]
                else:
                    buf.clear()
                break
            if idx > 0:
                self.discarded += idx
                del buf[:idx]
            if len(buf) < HEADER_LEN:
                break
            length = buf[3] | (buf[4] << 8)
            if length > MAX_PAYLOAD:
                # LEN is not trustworthy: skip this SOF and look for the next one.
                self.discarded += 1
                del buf[:1]
                continue
            total = FRAME_OVERHEAD + length
            if len(buf) < total:
                break
            frame = bytes(buf[:total])
            crc_rx = frame[6 + length] | (frame[7 + length] << 8)
            if crc16_modbus(frame[2:6 + length]) != crc_rx:
                self.discarded += 1
                del buf[:1]
                continue
            del buf[:total]
            self._ready.append(frame)
            new_frames.append(frame)
        return new_frames


def split_frame(raw: bytes) -> tuple[int, int, bytes] | None:
    """Parse one complete raw frame, returning ``(cmd, seq, payload)``; ``None`` if invalid."""
    if len(raw) < FRAME_OVERHEAD or raw[:2] != SOF:
        return None
    cmd, length, seq = struct.unpack_from("<BHB", raw, 2)
    if len(raw) != FRAME_OVERHEAD + length:
        return None
    if crc16_modbus(raw[2:6 + length]) != struct.unpack_from("<H", raw, 6 + length)[0]:
        return None
    return cmd, seq, raw[6:6 + length]


def parse_frame(buf: bytes) -> tuple[tuple[int, int, bytes] | None, int]:
    """Parse one frame from the start of the buffer (never raises).

    Returns ``(frame, consumed)``: ``frame`` is ``(cmd, seq, payload)``;
    when data is insufficient ``(None, 0)``; on bad data ``(None, n)`` means
    n bytes should be skipped.
    """
    if len(buf) < HEADER_LEN:
        if SOF.startswith(buf):
            return None, 0
        return None, max(1, len(buf))
    idx = buf.find(SOF)
    if idx < 0:
        return None, max(1, len(buf) - (1 if buf.endswith(SOF[:1]) else 0))
    if idx > 0:
        return None, idx
    length = buf[3] | (buf[4] << 8)
    if length > MAX_PAYLOAD:
        return None, 1
    total = FRAME_OVERHEAD + length
    if len(buf) < total:
        return None, 0
    return split_frame(bytes(buf[:total])), total


# ---------------------------------------------------------------------------
# Coordinate fields and position encoding/decoding
# ---------------------------------------------------------------------------
def validate_coord(coord_type: int, coord_system: int) -> int:
    """Validate TYPE / SYS and return the position dimension."""
    if coord_type not in COORD_TYPE_DIM:
        raise ValueError(
            "invalid COORD_TYPE: 0x%02X (supported: 0x00 XYZ / 0x01 XYZRxRyRz)"
            % coord_type
        )
    if coord_system not in COORD_SYSTEM_VALUES:
        raise ValueError(
            "invalid COORD_SYSTEM: 0x%02X (supported: 0x00 ACS / 0x01 MCS)"
            % coord_system
        )
    return COORD_TYPE_DIM[coord_type]


def pack_coord(coord_type: int, coord_system: int) -> bytes:
    """TYPE(U8) + SYS(U8). The common prefix of MOVE / READ_POS (HOME carries none)."""
    validate_coord(coord_type, coord_system)
    return struct.pack("<BB", coord_type, coord_system)


def unpack_coord(payload: bytes) -> tuple[int, int]:
    if len(payload) < 2:
        raise ValueError("missing TYPE / SYS: payload %d B" % len(payload))
    coord_type, coord_system = payload[0], payload[1]
    validate_coord(coord_type, coord_system)
    return coord_type, coord_system


def to_fixed(value: float) -> int:
    """REAL -> int32 (×1000, rounded to the nearest 1/1000)."""
    if value != value or value in (float("inf"), float("-inf")):
        raise ValueError("coordinate is not finite: %r" % value)
    fixed = int(round(float(value) * POS_SCALE))
    if fixed < _INT32_MIN or fixed > _INT32_MAX:
        raise ValueError(
            "coordinate %r out of int32×1000 range [%d, %d]"
            % (value, _INT32_MIN, _INT32_MAX)
        )
    return fixed


def from_fixed(fixed: int) -> float:
    return fixed / POS_SCALE


def pack_positions(values: Sequence[float], dim: int) -> bytes:
    """N × int32 (little-endian, ×1000)."""
    if len(values) != dim:
        raise ValueError("position dimension mismatch: need %d values, got %d" % (dim, len(values)))
    return b"".join(struct.pack("<i", to_fixed(v)) for v in values)


def unpack_positions(payload: bytes, dim: int, offset: int = 4) -> tuple[float, ...]:
    """Decode N × int32 starting at ``offset``."""
    need = offset + 4 * dim
    if len(payload) < need:
        raise ValueError("insufficient position data: need %d B, got %d B" % (need, len(payload)))
    return tuple(
        from_fixed(struct.unpack_from("<i", payload, offset + 4 * i)[0])
        for i in range(dim)
    )


# ---------------------------------------------------------------------------
# Command payloads
# ---------------------------------------------------------------------------
def pack_move(coord_type: int, coord_system: int, position: Sequence[float]) -> bytes:
    """MOVE: TYPE + SYS + N×int32 (×1000)."""
    dim = validate_coord(coord_type, coord_system)
    return pack_coord(coord_type, coord_system) + pack_positions(position, dim)


def pack_read_pos(coord_type: int, coord_system: int) -> bytes:
    """READ_POS: TYPE + SYS."""
    return pack_coord(coord_type, coord_system)


def pack_home() -> bytes:
    """HOME: empty payload (the target is determined by the PLC-side constant ARM1_tsHomePos)."""
    return b""


def pack_empty() -> bytes:
    """Empty payload for PING / POWER_* / CLOSE."""
    return b""


# ---------------------------------------------------------------------------
# ACK payload
# ---------------------------------------------------------------------------
def unpack_ack(payload: bytes) -> tuple[int, int, int]:
    """ACK: status(U8) + err(U16,LE) + busy(U8). Missing fields default to 0."""
    if len(payload) >= 4:
        return struct.unpack_from("<BHB", payload, 0)
    status = payload[0] if len(payload) >= 1 else 0
    err = struct.unpack_from("<H", payload, 1)[0] if len(payload) >= 3 else 0
    return status, err, 0


def unpack_ack_pos(payload: bytes, coord_type: int) -> tuple[float, ...]:
    """READ_POS ACK: status + err + busy + N×int32 (×1000)."""
    if coord_type not in COORD_TYPE_DIM:
        raise ValueError("invalid COORD_TYPE: 0x%02X" % coord_type)
    return unpack_positions(payload, COORD_TYPE_DIM[coord_type], offset=4)
