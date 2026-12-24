"""CASS PLC —— AA55 二进制帧协议编解码（唯一权威实现）。

对应 PLC 侧 POU：``POUS/TcpServer.XML``（CASS / MatrixControl，HDIC_X86STMotion）。


--------------------------------------------------------------------------
帧格式（全部小端）
--------------------------------------------------------------------------

    请求   AA 55 | CMD | LEN(2) | SEQ | PAYLOAD | CRC(2)
    应答   AA 55 | 80  | LEN(2) | SEQ | PAYLOAD | CRC(2)

    LEN      payload 字节数，不含 6 字节头和 2 字节 CRC；整帧 = 8 + LEN
    CRC      CRC16-Modbus（初值 0xFFFF，多项式 0xA001 反射）
             覆盖 CMD..PAYLOAD，即 [2 .. 5+LEN]，低字节在前
    SEQ      客户端自增，PLC 原样回传

--------------------------------------------------------------------------
命令表（请求 PAYLOAD）
--------------------------------------------------------------------------

    CMD   名称        PAYLOAD                       LEN     整帧
    0x00  PING        空                             0        8
    0x01  POWER_ON    空                             0        8
    0x02  POWER_OFF   空                             0        8
    0x03  HOME        空                             0        8
    0x04  MOVE        TYPE(1) SYS(1) 坐标(N×int32)  2+N×4   10+N×4
    0x05  READ_POS    TYPE(1) SYS(1)                 2       10
    0x0A  CLOSE       空                             0        8

    TYPE     0 = 三维 XYZ，1 = 六维 XYZRxRyRz
             必须等于 PLC 侧 ARM1_tsCoordType（本工程为 1），否则 status=1
    SYS      0 = ACS 关节角，1 = MCS 笛卡尔位姿
    坐标     int32 小端，值 = 实际值 × 1000
             MCS 下 XYZ 单位 mm、RXRYRZ 单位度；ACS 下全为度

--------------------------------------------------------------------------
应答 PAYLOAD（CMD 恒为 0x80）
--------------------------------------------------------------------------

    status(1) | err(2,LE) | busy(1) | [N×int32]

    status   0 成功  1 参数错  2 运动失败  3 未知命令  4 未就绪  5 超时
    err      出错细节（运动块的 ErrorID），成功为 0
    busy     恒为 0（同步模型，ACK 发出时动作已完成）
    坐标     仅 READ_POS 成功时存在，编码同请求

--------------------------------------------------------------------------
同步模型带来的后果（client 层实现，这里只记录事实）
--------------------------------------------------------------------------

  - ACK 在动作**完成之后**才发：MOVE 等到位、HOME 等回零、POWER_* 等使能完成
  - 运动中 PLC 不读新帧：MOVE 期间发 PING 不会得到应答
  - PLC 单会话：同时只服务一个连接
  - 没有 STOP、没有速度字段、没有忙状态上报
  - 固件等待上限：POWER_* 20 s（tsWaitPwr=20000@1ms），
    HOME/MOVE 120 s（tsWaitMov=120000@1ms），超时回 status=5
"""

from __future__ import annotations

import struct
from collections.abc import Sequence

# ---------------------------------------------------------------------------
# 帧常量
# ---------------------------------------------------------------------------
SOF = bytes([0xAA, 0x55])
HEADER_LEN = 6
CRC_LEN = 2
FRAME_OVERHEAD = HEADER_LEN + CRC_LEN          # 8
MAX_PAYLOAD = 512                              # PLC 侧 LEN > 512 丢弃并重同步

# 坐标定点比例：int32 存「实际值 × 1000」。
POS_SCALE = 1000.0
_INT32_MIN = -2147483648
_INT32_MAX = 2147483647

# 编码约束的对外说明（给调用方和日志用）
FIXED_NOTE = "位置一律 int32 小端，值 = 实际值 × 1000（0.001 分辨率，非 IEEE754）"

# ---------------------------------------------------------------------------
# 命令码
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
    STATUS_BAD_ARG: "参数错误",
    STATUS_MOTION_ERROR: "运动失败",
    STATUS_UNKNOWN_CMD: "未知命令",
    STATUS_NOT_READY: "未就绪(未上电/位置无效)",
    STATUS_TIMEOUT: "超时",
}

# 兼容旧名。注意：旧接口把 status=1 叫作“忙”，而固件里 1 是参数错；
# 新代码请直接用 STATUS_BAD_ARG / STATUS_MOTION_ERROR。
STATUS_BUSY = STATUS_BAD_ARG
STATUS_ERROR = STATUS_MOTION_ERROR

# ---------------------------------------------------------------------------
# 坐标类型 / 坐标系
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
    """CRC16-Modbus：初值 0xFFFF，多项式 0xA001（反射）。"""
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
# 组帧
# ---------------------------------------------------------------------------
def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    """组装一帧请求。CRC 覆盖 CMD..PAYLOAD，即 [2 .. 5+LEN]。"""
    if not 0 <= cmd <= 0xFF:
        raise ValueError("cmd 越界: %r" % cmd)
    if not 0 <= seq <= 0xFF:
        raise ValueError("seq 越界: %r" % seq)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("载荷过长: %d > %d" % (len(payload), MAX_PAYLOAD))
    body = bytes([cmd]) + struct.pack("<H", len(payload)) + bytes([seq]) + payload
    return SOF + body + struct.pack("<H", crc16_modbus(body))


# ---------------------------------------------------------------------------
# 切帧
# ---------------------------------------------------------------------------
class FrameSplitter:
    """把 TCP 字节流切成帧。

    与旧 ``parse_frame`` 的区别：**不抛异常**。SOF 错位、LEN 越界、CRC 错
    都只是丢弃若干字节后重新同步，然后继续切——与 PLC 侧状态 30 的行为一致
    （固件同样是在流里找下一个 SOF）。这样一次串帧不会让整个会话作废。

    完好的帧也可能不是本次请求的应答（非 ACK、SEQ 不符），由调用方按
    cmd / seq 过滤，不在这里判断。
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._ready: list[bytes] = []   # 已切出、待调用方取走的完整帧
        self.discarded = 0              # 累计丢弃的坏字节（诊断用）

    def reset(self) -> None:
        self._buf.clear()
        self._ready.clear()

    @property
    def pending(self) -> int:
        return len(self._buf) + len(self._ready)

    def drain(self) -> list[bytes]:
        """取走所有已切出的帧。"""
        frames, self._ready = self._ready, []
        return frames

    def feed(self, data: bytes) -> list[bytes]:
        """喂入新收到的字节，返回本次新切出的完整**原始帧**（含 SOF 与 CRC）。

        没切完的半包留在内部缓冲里，下次 ``feed`` 继续；已切出但调用方没取走
        的帧留在内部队列，可用 ``drain()`` 取出。
        """
        if data:
            self._buf += data
        new_frames: list[bytes] = []
        buf = self._buf
        while True:
            idx = buf.find(SOF)
            if idx < 0:
                # 没有帧头：只保留末尾可能是半个 SOF 的 0xAA。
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
                # LEN 不可信：跳过这个 SOF，继续找下一个。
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
    """解一帧完整原始帧，返回 ``(cmd, seq, payload)``；非法返回 ``None``。"""
    if len(raw) < FRAME_OVERHEAD or raw[:2] != SOF:
        return None
    cmd, length, seq = struct.unpack_from("<BHB", raw, 2)
    if len(raw) != FRAME_OVERHEAD + length:
        return None
    if crc16_modbus(raw[2:6 + length]) != struct.unpack_from("<H", raw, 6 + length)[0]:
        return None
    return cmd, seq, raw[6:6 + length]


def parse_frame(buf: bytes) -> tuple[tuple[int, int, bytes] | None, int]:
    """从缓冲区开头解析一帧（不抛异常）。

    返回 ``(frame, consumed)``：``frame`` 为 ``(cmd, seq, payload)``；
    数据不足时 ``(None, 0)``；坏数据返回 ``(None, n)`` 表示应跳过 n 字节。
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
# 坐标字段与位置编解码
# ---------------------------------------------------------------------------
def validate_coord(coord_type: int, coord_system: int) -> int:
    """校验 TYPE / SYS，返回位置维度。"""
    if coord_type not in COORD_TYPE_DIM:
        raise ValueError(
            "非法 COORD_TYPE: 0x%02X（支持 0x00 XYZ / 0x01 XYZRxRyRz）"
            % coord_type
        )
    if coord_system not in COORD_SYSTEM_VALUES:
        raise ValueError(
            "非法 COORD_SYSTEM: 0x%02X（支持 0x00 ACS / 0x01 MCS）"
            % coord_system
        )
    return COORD_TYPE_DIM[coord_type]


def pack_coord(coord_type: int, coord_system: int) -> bytes:
    """TYPE(U8) + SYS(U8)。MOVE / READ_POS 的公共前缀（HOME 不带）。"""
    validate_coord(coord_type, coord_system)
    return struct.pack("<BB", coord_type, coord_system)


def unpack_coord(payload: bytes) -> tuple[int, int]:
    if len(payload) < 2:
        raise ValueError("缺少 TYPE / SYS: 载荷 %d B" % len(payload))
    coord_type, coord_system = payload[0], payload[1]
    validate_coord(coord_type, coord_system)
    return coord_type, coord_system


def to_fixed(value: float) -> int:
    """REAL → int32（×1000，四舍五入到最近的 1/1000）。"""
    if value != value or value in (float("inf"), float("-inf")):
        raise ValueError("坐标不是有限数: %r" % value)
    fixed = int(round(float(value) * POS_SCALE))
    if fixed < _INT32_MIN or fixed > _INT32_MAX:
        raise ValueError(
            "坐标 %r 超出 int32×1000 范围 [%d, %d]"
            % (value, _INT32_MIN, _INT32_MAX)
        )
    return fixed


def from_fixed(fixed: int) -> float:
    return fixed / POS_SCALE


def pack_positions(values: Sequence[float], dim: int) -> bytes:
    """N × int32（小端，×1000）。"""
    if len(values) != dim:
        raise ValueError("位置维度不符：需要 %d 个值，收到 %d 个" % (dim, len(values)))
    return b"".join(struct.pack("<i", to_fixed(v)) for v in values)


def unpack_positions(payload: bytes, dim: int, offset: int = 4) -> tuple[float, ...]:
    """从 ``offset`` 起解出 N × int32。"""
    need = offset + 4 * dim
    if len(payload) < need:
        raise ValueError("位置数据不足: 需要 %d B，收到 %d B" % (need, len(payload)))
    return tuple(
        from_fixed(struct.unpack_from("<i", payload, offset + 4 * i)[0])
        for i in range(dim)
    )


# ---------------------------------------------------------------------------
# 命令载荷
# ---------------------------------------------------------------------------
def pack_move(coord_type: int, coord_system: int, position: Sequence[float]) -> bytes:
    """MOVE：TYPE + SYS + N×int32（×1000）。"""
    dim = validate_coord(coord_type, coord_system)
    return pack_coord(coord_type, coord_system) + pack_positions(position, dim)


def pack_read_pos(coord_type: int, coord_system: int) -> bytes:
    """READ_POS：TYPE + SYS。"""
    return pack_coord(coord_type, coord_system)


def pack_home() -> bytes:
    """HOME：空载荷（目标由 PLC 侧常量 ARM1_tsHomePos 决定）。"""
    return b""


def pack_empty() -> bytes:
    """PING / POWER_* / CLOSE 的空载荷。"""
    return b""


# ---------------------------------------------------------------------------
# ACK 载荷
# ---------------------------------------------------------------------------
def unpack_ack(payload: bytes) -> tuple[int, int, int]:
    """ACK：status(U8) + err(U16,LE) + busy(U8)。载荷不足按缺省补 0。"""
    if len(payload) >= 4:
        return struct.unpack_from("<BHB", payload, 0)
    status = payload[0] if len(payload) >= 1 else 0
    err = struct.unpack_from("<H", payload, 1)[0] if len(payload) >= 3 else 0
    return status, err, 0


def unpack_ack_pos(payload: bytes, coord_type: int) -> tuple[float, ...]:
    """READ_POS 的 ACK：status + err + busy + N×int32（×1000）。"""
    if coord_type not in COORD_TYPE_DIM:
        raise ValueError("非法 COORD_TYPE: 0x%02X" % coord_type)
    return unpack_positions(payload, COORD_TYPE_DIM[coord_type], offset=4)
