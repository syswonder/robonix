"""RobonixClient —— 与 CASS PLC 的 TCP 会话层（同步逐帧握手）。

职责边界：把一条命令变成一帧、发出去、等同一 SEQ 的 ACK，返回 :class:`Result`。
不含运动学、轨迹或业务配置。

语义要点（都来自 ``POUS/TcpServer.XML`` 与联调实测）：

1. 角色：PLC 是 Server（监听 2000），本类是 Client；PLC **单会话**，
   同一时刻只服务一个连接。
2. 逐帧同步：发一帧 → 等同一 SEQ 的 ACK → 才发下一帧。ACK 在动作**完成之后**
   才回（MOVE 等到位、HOME 等回零、POWER_* 等使能完成），所以超时必须按动作量
   估算，不能用固定值。运动中 PLC 不读新帧，期间发 PING 也不会回。
3. 退出必须发 CLOSE_SESSION(0x0A)：固件在状态 50 把 ACK 的 ``SendDone`` 等到
   之后才进状态 90 关连接。客户端等到 ACK 就 close，PLC 会停在 20<->60 死循环，
   表现为「连得上、永远不回帧」，只能断电复位。因此本类 ``close()`` 总是先试握手。
4. **超时之后不要重连。** 超时说明 PLC 没读那一帧（多半在状态 40 执行），
   状态机已不在正常流转，重连只会往 backlog 塞僵尸连接。判定失效就停机等待复位。
5. 位置是 **int32（值 ×1000）**，不是 IEEE754 double——依据是固件
   ``ARM1_tsTgt[i] := DINT_TO_REAL(...) / 1000.0`` 与 ACK 里的
   ``REAL_TO_DINT(pos * 1000.0)``。

结果结构
--------
所有命令返回 :class:`Result`，不抛异常（除 ``close_session`` 的断链外，
``request`` 也会把链路/超时折进 ``Result.transport_*``）。两个维度不能混：

    transport_ok=False   → 话没送到（链路 / 超时 / 格式）
    status != 0          → PLC 收到了但拒绝（参数 / 未就绪 / 运动失败 …）
"""

from __future__ import annotations

import logging
import math
import socket
import time
from collections.abc import Sequence
from dataclasses import dataclass

from . import protocol as proto

log = logging.getLogger(__name__)

DEFAULT_PORT = 2000
RECV_CHUNK = 4096

# 传输层错误码（与协议错误码语义一致，供日志/告警统一解读）
TE_OK = 0
TE_LINK = 1
TE_SEND = 2
TE_TIMEOUT = 3
TE_BAD_REPLY = 4
TE_QUEUE_FULL = 5
TE_FORBIDDEN = 6
TE_BAD_ARG = 7

TE_TEXT = {
    TE_OK: "OK",
    TE_LINK: "链路",
    TE_SEND: "发送",
    TE_TIMEOUT: "超时",
    TE_BAD_REPLY: "应答格式",
    TE_QUEUE_FULL: "忙",
    TE_FORBIDDEN: "白名单",
    TE_BAD_ARG: "参数",
}

# 超时基线（秒）。虽然固件有 tsWaitPwr=20s / tsWaitMov=120s 的上限，
# 客户端预算仍应由调用方按动作量估算，这几个只是缺省值。
TMO_PING = 3.0
TMO_POWER = 30.0        # 固件上限 20 s，留余量
TMO_POS = 5.0
TMO_MOVE = 120.0
TMO_HOME = 120.0


class PlcError(Exception):
    """PLC 明确回了非 0 状态：命令被拒，但链路是好的。"""


class PlcTimeout(TimeoutError):
    """等 ACK 超时。此时连接状态不确定，应丢弃连接。"""


class PlcLinkError(ConnectionError):
    """链路层错误：连不上、被对端关闭、send 失败。"""


@dataclass
class Result:
    """一条命令的完整结果。"""

    cmd: int = -1
    transport_ok: bool = False
    transport_error: int = TE_OK
    status: int = -1                 # transport_ok=False 时置 -1：PLC 没说话
    err: int = 0
    busy: int = 0
    elapsed: float = 0.0
    values: tuple[float, ...] = ()
    raw: bytes = b""

    @property
    def ok(self) -> bool:
        """链路通且 PLC 回 OK。"""
        return self.transport_ok and self.status == proto.STATUS_OK

    @property
    def valid(self) -> bool:
        """位置数据是否可信（与 ok 同义）。"""
        return self.ok

    def line(self) -> str:
        name = proto.cmd_name(self.cmd) if self.cmd >= 0 else "-"
        if not self.transport_ok:
            return "[%s] FAIL  链路失败: %s  %.2fs" % (
                name, TE_TEXT.get(self.transport_error, "?"), self.elapsed)
        s = "[%-8s] %-4s status=%d(%s)  err=%d  busy=%d  %.2fs" % (
            name,
            "OK" if self.ok else "FAIL",
            self.status,
            proto.status_text(self.status),
            self.err,
            self.busy,
            self.elapsed,
        )
        if self.values:
            s += "\n           " + format_position(self.values)
        return s

    __str__ = line


def format_position(values: Sequence[float]) -> str:
    """把位置格式化成 ``X=.. Y=.. Z=.. RX=.. RY=.. RZ=..``（mm / deg）。"""
    names = ("X", "Y", "Z", "RX", "RY", "RZ")
    return "  ".join(
        "%s=%9.3f" % (names[i] if i < len(names) else "A%d" % i, v)
        for i, v in enumerate(values)
    )


def parse_position(text: str, dim: int = 6) -> tuple[float, ...]:
    """把 ``"90 -90 0 0 90 0"`` 或逗号分隔解析成 ``dim`` 个 float。"""
    parts = text.replace(",", " ").split()
    if len(parts) != dim:
        raise ValueError("需要 %d 个数，收到 %d 个" % (dim, len(parts)))
    values = tuple(float(p) for p in parts)
    for v in values:
        if not math.isfinite(v):
            raise ValueError("坐标含非有限数: %r" % (v,))
    return values


class RobonixClient:
    """与 PLC 的同步一问一答连接。线程不安全：同一实例同时只应被一个线程使用。"""

    def __init__(
        self,
        host: str,
        port: int = DEFAULT_PORT,
        timeout: float = TMO_PING,
        connect_timeout: float = 3.0,
        coord_type: int = proto.COORD_TYPE_XYZ_RX_RY_RZ,
    ):
        self.host = host
        self.port = int(port) if port else DEFAULT_PORT
        self.timeout = float(timeout)
        self.connect_timeout = float(connect_timeout)
        # 本设备的 ARM1_tsCoordType。READ_POS / MOVE 的 TYPE 必须与它一致，否则 PLC 回 status=1。
        self.coord_type = int(coord_type)
        proto.validate_coord(self.coord_type, proto.COORD_SYSTEM_ACS)
        self._sock: socket.socket | None = None
        self._splitter = proto.FrameSplitter()
        self._seq = 0
        # 上一条命令的链路是否已经不可信（超时 / 断链 / 坏帧）。
        # 置位后 request() 直接返回 TE_LINK，不会在脏通道上继续发帧。
        self._broken = False
        self._broken_reason = ""

    # ------------------------------------------------------------------
    # 连接管理
    # ------------------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        """建立连接。失败抛 ``PlcLinkError``。"""
        self.close()
        try:
            sock = socket.create_connection(
                (self.host, self.port), timeout=self.connect_timeout
            )
        except OSError as exc:
            raise PlcLinkError("连接 %s:%d 失败: %s" % (self.host, self.port, exc)) from exc
        sock.settimeout(self.timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        self._sock = sock
        self._splitter.reset()
        self._seq = 0
        self._broken = False
        self._broken_reason = ""
        log.debug("已连接 %s:%d", self.host, self.port)

    def close(self) -> None:
        """直接关 socket（不走握手）。正常退出请用 ``close_session()``。"""
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None

    def __enter__(self) -> "RobonixClient":
        self.connect()
        return self

    def __exit__(self, *exc) -> None:
        self.close_session(quiet=True)
        self.close()

    def close_session(self, quiet: bool = False) -> bool:
        """0x0A 关闭会话，返回是否拿到了 PLC 的 ACK。

        固件：收到 0x0A → 状态 50 回 ACK → ``SendDone`` 之后进状态 90
        ``Close FB``（发 FIN）→ 状态 0 → 10 重新 Accept。客户端至少要等到
        ACK 再关 socket，否则 PLC 的 Close FB 可能还没执行完就被下一次
        Accept 撞上，状态机卡在 20/30。
        """
        if self._sock is None:
            return False
        if self._broken:
            # 通道上可能躺着迟到的 ACK，发 0x0A 也读不干净，不如直接关。
            log.info("通道已失效（%s），跳过 0x0A 握手", self._broken_reason)
            return False
        res = self.request(proto.CMD_CLOSE, timeout=TMO_PING)
        ok = res.transport_ok
        if not ok and not quiet:
            log.warning("CLOSE 未获确认: %s", res.line())
        return ok

    def mark_broken(self, reason: str) -> None:
        self._broken = True
        self._broken_reason = reason

    # ------------------------------------------------------------------
    # 底层收发
    # ------------------------------------------------------------------
    def _next_seq(self) -> int:
        # 固件不校验 SEQ，只原样回带；这里保持 0..255 循环即可。
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        return seq

    def _send(self, cmd: int, seq: int, payload: bytes) -> None:
        assert self._sock is not None
        frame = proto.build_frame(cmd, seq, payload)
        try:
            self._sock.sendall(frame)
        except OSError as exc:
            raise PlcLinkError("发送失败: %s" % exc) from exc

    def _recv_until(self, seq: int, deadline: float) -> tuple[int, bytes]:
        """读帧直到拿到本次 SEQ 的 ACK，返回 ``(status, payload)``。

        只按 seq 匹配，不检查 cmd（ACK 恒为 0x80）。非本次 SEQ 的帧（包括
        上一条超时后迟到的 ACK）直接丢弃。超过 deadline 抛 ``PlcTimeout``，
        对端关闭 / socket 错误抛 ``PlcLinkError``。
        """
        if self._sock is None:
            raise PlcLinkError("未连接")
        while True:
            hit = self._take_ack(seq)
            if hit is not None:
                return hit

            remain = deadline - time.monotonic()
            if remain <= 0:
                raise PlcTimeout("等待应答超时（%.1fs）" % (self.timeout,))
            try:
                self._sock.settimeout(remain)
                chunk = self._sock.recv(RECV_CHUNK)
            except socket.timeout:
                raise PlcTimeout("等待应答超时") from None
            except OSError as exc:
                raise PlcLinkError("接收失败: %s" % exc) from exc
            if not chunk:
                raise PlcLinkError("对端关闭了连接")
            self._splitter.feed(chunk)

    def _take_ack(self, seq: int) -> tuple[int, bytes] | None:
        """从待处理拆出来的帧里找本次 seq 的 ACK；其余帧一律丢弃。

        迟到的 ACK（上一条超时命令的）和非 ACK 帧都不能留给下一条命令。
        """
        hit: tuple[int, bytes] | None = None
        for raw in self._splitter.drain():
            parsed = proto.split_frame(raw)
            if parsed is None:
                continue
            cmd, fseq, payload = parsed
            if cmd == proto.CMD_ACK and fseq == seq and hit is None:
                status, _, _ = proto.unpack_ack(payload)
                hit = (status, payload)
        return hit

    # ------------------------------------------------------------------
    # 通用请求
    # ------------------------------------------------------------------
    def request(
        self,
        cmd: int,
        payload: bytes = b"",
        timeout: float | None = None,
    ) -> Result:
        """发送一帧并等活动完成后的 ACK，返回 :class:`Result`（不抛异常）。"""
        if self._sock is None:
            return Result(cmd=cmd, transport_error=TE_LINK)
        if self._broken:
            log.warning("%s 未发送：通道已失效（%s）", proto.cmd_name(cmd), self._broken_reason)
            return Result(cmd=cmd, transport_error=TE_LINK)

        budget = self.timeout if timeout is None else float(timeout)
        seq = self._next_seq()
        started = time.monotonic()
        try:
            self._send(cmd, seq, payload)
        except PlcLinkError as exc:
            log.warning("%s 发送失败: %s", proto.cmd_name(cmd), exc)
            self.mark_broken("send failed")
            return Result(cmd=cmd, transport_error=TE_SEND,
                          elapsed=time.monotonic() - started)

        try:
            status, ack_payload = self._recv_until(seq, started + budget)
        except PlcTimeout as exc:
            log.warning("%s 超时: %s", proto.cmd_name(cmd), exc)
            self.mark_broken("timeout")
            return Result(cmd=cmd, transport_error=TE_TIMEOUT,
                          elapsed=time.monotonic() - started)
        except PlcLinkError as exc:
            log.warning("%s 链路错误: %s", proto.cmd_name(cmd), exc)
            self.mark_broken("link error")
            return Result(cmd=cmd, transport_error=TE_LINK,
                          elapsed=time.monotonic() - started)

        elapsed = time.monotonic() - started
        _, err, busy = proto.unpack_ack(ack_payload)
        return Result(
            cmd=cmd,
            transport_ok=True,
            status=status,
            err=err,
            busy=busy,
            elapsed=elapsed,
            raw=ack_payload,
        )

    # ------------------------------------------------------------------
    # 六条命令
    # ------------------------------------------------------------------
    def ping(self, timeout: float | None = None) -> Result:
        return self.request(proto.CMD_PING, timeout=timeout or TMO_PING)

    def power_on(self, timeout: float | None = None) -> Result:
        """上电/使能。PLC 等 ARM1_powerDone 后回 ACK，固件上限 20 s。"""
        return self.request(proto.CMD_POWER_ON, timeout=timeout or TMO_POWER)

    def power_off(self, timeout: float | None = None) -> Result:
        return self.request(proto.CMD_POWER_OFF, timeout=timeout or TMO_POWER)

    def home(self, timeout: float | None = None) -> Result:
        """回零。目标由 PLC 侧 ARM1_tsHomePos 决定，不带载荷。"""
        return self.request(proto.CMD_HOME, timeout=timeout or TMO_HOME)

    def move(
        self,
        position: Sequence[float],
        coord_system: int = proto.COORD_SYSTEM_MCS,
        timeout: float | None = None,
        coord_type: int | None = None,
    ) -> Result:
        """在指定坐标系执行运动。``position`` 为实际值（mm / deg）。"""
        ctype = self.coord_type if coord_type is None else int(coord_type)
        try:
            payload = proto.pack_move(ctype, coord_system, position)
        except ValueError as exc:
            log.warning("move 参数非法，未发帧: %s", exc)
            return Result(cmd=proto.CMD_MOVE, transport_error=TE_BAD_ARG)
        return self.request(proto.CMD_MOVE, payload, timeout or TMO_MOVE)

    def move_to(self, position: Sequence[float], **kwargs) -> Result:
        """``move`` 的别名：完整 6 维位姿。"""
        return self.move(position, **kwargs)

    def read_pos(
        self,
        coord_system: int = proto.COORD_SYSTEM_MCS,
        timeout: float | None = None,
        coord_type: int | None = None,
    ) -> Result:
        """读取实际位置，位置放在 ``Result.values``（成功时）。"""
        ctype = self.coord_type if coord_type is None else int(coord_type)
        try:
            payload = proto.pack_read_pos(ctype, coord_system)
            dim = proto.validate_coord(ctype, coord_system)
        except ValueError as exc:
            log.warning("read_pos 参数非法，未发帧: %s", exc)
            return Result(cmd=proto.CMD_READ_POS, transport_error=TE_BAD_ARG)
        res = self.request(proto.CMD_READ_POS, payload, timeout or TMO_POS)
        if res.ok and res.raw:
            try:
                res.values = proto.unpack_positions(res.raw, dim, offset=4)
            except ValueError as exc:
                log.warning("READ_POS 应答位置解析失败: %s", exc)
                res.transport_ok = False
                res.transport_error = TE_BAD_REPLY
        return res

    # ------------------------------------------------------------------
    # 辅助
    # ------------------------------------------------------------------
    def estimate_move_timeout(
        self,
        base: Sequence[float] | None,
        target: Sequence[float],
        speed: float = 20.0,
        ceiling: float = TMO_MOVE,
    ) -> float:
        """按线速度估算 MOVE 的等待上限。

        协议里没有速度字段，ACK 又在到位后才回，只能「距离 ÷ 名义速度」估。
        没有位置基准时直接给 ceiling。这是**安全上限**，不是控制参数。
        """
        if base is None or speed <= 0.0:
            return ceiling
        n = min(3, len(base), len(target))
        if n <= 0:
            return ceiling
        dist = math.dist(tuple(base[:n]), tuple(target[:n]))
        return min(ceiling, max(30.0, dist / speed * 3.0 + 15.0))

    def __repr__(self) -> str:
        state = "connected" if self.connected else "closed"
        if self._broken:
            state += ",broken"
        return "<RobonixClient %s:%d %s>" % (self.host, self.port, state)
