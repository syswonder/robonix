"""PLC 会话管理：串行、白名单、冷却、失效后不重连。

**本模块不实现协议。** 字节布局、CRC、载荷、切帧全部在 ``plc_sdk`` 里，
那是标准件，只读不改。这里只回答「什么时候能连、连上了怎么排队」——
这部分是**部署策略**，不是协议。

为什么要这一层（每条都来自 ``plc_sdk/protocol.py`` 与联调实测）
-------------------------------------------------------
1. **同一目标串行**：PLC 是单连接服务器，同一时刻只服务一条命令。并发必须在
   进程内排队，多开连接只会互相挤掉。拿不到锁就按 ``queue_timeout_s`` 等，
   超时回 ``TE_QUEUE_FULL(5)``。
2. **白名单在发 SYN 之前**：不在 ``allowed_hosts`` 里的目标回 ``TE_FORBIDDEN(6)``，
   一个字节都不发。AA55 没有会话隔离，网段里任何认这个帧的设备都会被驱动。
3. **建连失败要冷却**：失败后 ``connect_backoff_s`` 内不再发 SYN。
4. **超时/断链后不自动重连**：通道失效说明那条命令的 ACK 可能还躺在 socket 里，
   重连只会让状态机更乱。此时该目标被标记为 poisoned，后续请求直接回
   ``TE_LINK(1)``，等操作方断电复位并重启服务。
   自动重连看起来更友好，但会把「必须复位」变成「时好时坏」——更难查。
   唯一例外是 ``reconnect_grace_s``：刚建连后 PING 不应答，通常是 PLC 还在从
   上一次断开里恢复（实测约 8 s 空窗），等一会儿再试一次是同一条目标内部的
   动作，不算重连。
"""

from __future__ import annotations

import logging
import math
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass

from . import conventions as conv
from .plc_sdk.client import (
    TE_BAD_ARG,
    TE_FORBIDDEN,
    TE_LINK,
    TE_QUEUE_FULL,
    PlcLinkError,
    RobonixClient,
)

log = logging.getLogger("hdu_cass_plc.link")

# PLC 的坐标维度是**设备属性**（固件 ARM1_tsCoordType），本工程为 6 维。
# 发 3 维会被回 status=1(BAD_ARG)，所以这里固定，不暴露给调用方。
# 这是**协议线宽**（ACS 与 MCS 都按 6 维收），不是「本体有几个关节」——
# 本体的关节数由清单 config.dof 决定，见 conventions.WIRE_DIM。
COORD_TYPE = 1

# 这些 transport_error 说明链路本身已不可信（发送失败 / 等 ACK 超时 /
# 应答格式错 / 建连失败）。出现一次就把目标标记为 poisoned：PLC 单会话，
# 脏通道上继续发帧只会让状态机更难恢复。
# 5（忙）、6（白名单）、7（参数）不算——它们说明链路是好的。
_CHANNEL_LOST = frozenset({1, 2, 3, 4})


@dataclass
class Reply:
    """一条命令的结果，字段与契约应答一一对应。

    成功的 ``Reply`` 来自 ``plc_sdk.Result``；失败的直接在这里造，
    ``plc_status`` 恒为 -1（PLC 根本没说话）。
    """

    transport_ok: bool = False
    transport_error: int = 0
    plc_status: int = -1
    plc_err: int = 0
    plc_busy: int = 0
    values: tuple = ()
    elapsed: float = 0.0
    detail: str = ""

    @property
    def ok(self) -> bool:
        return self.transport_ok and self.plc_status == 0

    @classmethod
    def failure(cls, code: int, message: str = "", elapsed: float = 0.0):
        return cls(
            transport_ok=False, transport_error=code, plc_status=-1,
            elapsed=elapsed, detail=message,
        )

    @classmethod
    def from_client(cls, res) -> "Reply":
        """``plc_sdk.Result`` → ``Reply``。字段改名只发生在这里。"""
        if not res.transport_ok:
            return cls(
                transport_ok=False,
                transport_error=res.transport_error,
                plc_status=-1,
                elapsed=res.elapsed,
            )
        return cls(
            transport_ok=True,
            transport_error=res.transport_error,
            plc_status=res.status,
            plc_err=res.err,
            plc_busy=res.busy,
            values=tuple(float(v) for v in res.values),
            elapsed=res.elapsed,
        )


class PoolError(Exception):
    """带传输错误码的会话错误。``transport_error`` 直接进契约应答。"""

    def __init__(self, transport_error: int, message: str):
        self.transport_error = int(transport_error)
        super().__init__(message)


class _Target:
    """一个 ``host:port`` 的运行状态。"""

    __slots__ = (
        "host", "port", "lock", "waiters", "client",
        "last_used", "backoff_until", "poisoned", "requests",
    )

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.lock = threading.Lock()      # 串行：PLC 单会话
        self.waiters = 0
        self.client: RobonixClient | None = None
        self.last_used = 0.0
        self.backoff_until = 0.0
        self.poisoned = ""                # 非空 = 通道失效，不再重连
        self.requests = 0

    @property
    def endpoint(self) -> str:
        return "%s:%d" % (self.host, self.port)


class TargetPool:
    """按 ``(host, port)`` 管理会话。线程安全。"""

    def __init__(
        self,
        *,
        allowed_hosts=(),
        connect_timeout: float = 3.0,
        io_timeout: float = 3.0,
        queue_timeout: float = 5.0,
        max_queue_depth: int = 8,
        idle_timeout: float = 0.0,
        connect_backoff: float = 5.0,
        reconnect_grace: float = 8.0,
    ):
        self._allowed = tuple(allowed_hosts or ())
        self._connect_timeout = float(connect_timeout)
        self._io_timeout = float(io_timeout)
        self._queue_timeout = float(queue_timeout)
        self._max_queue_depth = int(max_queue_depth)
        self._idle_timeout = float(idle_timeout)
        self._backoff = float(connect_backoff)
        self._grace = float(reconnect_grace)

        self._lock = threading.Lock()
        self._targets: dict = {}

    # ── 目标管理 ────────────────────────────────────────────────────────
    def _target_for(self, host: str, port: int) -> _Target:
        key = (host, port)
        with self._lock:
            target = self._targets.get(key)
            if target is None:
                target = _Target(host, port)
                self._targets[key] = target
            return target

    def _check_target(self, host: str, port: int) -> None:
        if not host or not (0 < port < 65536):
            raise PoolError(
                TE_BAD_ARG,
                "目标地址不合法：%r:%r（请求没填，workcell.yaml 里也没有）"
                % (host, port),
            )
        if self._allowed and host not in self._allowed:
            raise PoolError(
                TE_FORBIDDEN,
                "目标 %s 不在白名单 %s 里（workcell.yaml 的 tcp.allowed_hosts）"
                % (host, ", ".join(self._allowed)),
            )

    def _reserve(self, target: _Target) -> None:
        with self._lock:
            if target.waiters >= self._max_queue_depth:
                raise PoolError(
                    TE_QUEUE_FULL,
                    "%s 已有 %d 个请求在排队（max_queue_depth=%d）"
                    % (target.endpoint, target.waiters, self._max_queue_depth),
                )
            target.waiters += 1

    def _unreserve(self, target: _Target) -> None:
        with self._lock:
            if target.waiters:
                target.waiters -= 1

    # ── 建连 / 拆除 ─────────────────────────────────────────────────────
    def _new_client(self, target: _Target) -> RobonixClient:
        return RobonixClient(
            target.host,
            target.port,
            timeout=self._io_timeout,
            connect_timeout=self._connect_timeout,
            coord_type=COORD_TYPE,
        )

    def _open(self, target: _Target) -> RobonixClient:
        """建连并 PING 一次。失败抛 :class:`PoolError`。"""
        try:
            cli = self._new_client(target)
            cli.connect()
        except (PlcLinkError, OSError) as exc:
            target.backoff_until = time.monotonic() + self._backoff
            raise PoolError(
                TE_LINK, "连接 %s 失败：%s" % (target.endpoint, exc)
            ) from exc

        if cli.ping(timeout=self._io_timeout).transport_ok:
            return cli

        # 连上了但不回 ACK：PLC 多半还在从上一次断开里恢复。
        # 这是唯一允许「等一会儿再试」的场景，而且仍在该目标的串行锁内。
        cli.close()
        if self._grace > 0:
            log.warning(
                "%s 已连上但 PING 无应答，等 %.1fs 后重试一次"
                "（PLC 从断开到重新 Accept 有约 8 s 空窗）",
                target.endpoint, self._grace,
            )
            time.sleep(self._grace)
            try:
                cli = self._new_client(target)
                cli.connect()
                if cli.ping(timeout=self._io_timeout).transport_ok:
                    return cli
                cli.close()
            except (PlcLinkError, OSError) as exc:
                target.backoff_until = time.monotonic() + self._backoff
                raise PoolError(
                    TE_LINK, "连接 %s 失败：%s" % (target.endpoint, exc)
                ) from exc

        target.backoff_until = time.monotonic() + self._backoff
        raise PoolError(
            TE_LINK,
            "%s 已连上但 PING 无应答：PLC 可能停在旧会话上，需要断电复位"
            % target.endpoint,
        )

    def _close_target(self, target: _Target, reason: str = "") -> None:
        cli, target.client = target.client, None
        if cli is None:
            return
        if reason:
            log.info("%s 关闭会话：%s", target.endpoint, reason)
        try:
            # 必须走 0x0A 握手，裸关 socket 会让 PLC 卡在旧会话上。
            cli.close_session(quiet=True)
        except Exception:  # noqa: BLE001  关闭路径不允许抛
            pass
        try:
            cli.close()
        except Exception:  # noqa: BLE001
            pass

    def poison(self, host: str, port: int, reason: str) -> None:
        """把目标标记为「通道已失效」，之后不再自动重连。

        只由 :meth:`session` 的使用方按 ``Result.transport_error`` 触发：
        ``plc_sdk`` 的公开 API 已经把这个维度编码在 ``transport_error`` 里，
        不需要去读它的私有字段。

        顺手关掉旧会话（不阻塞：拿不到锁说明有请求在途，此时锁的持有者
        本身也会在返回后看到 poisoned）。这样 ``stats()`` 不再对一个已失效
        的通道显示 connected。
        """
        target = self._target_for(host, port)
        if not target.poisoned:
            target.poisoned = reason
            log.warning(
                "%s 通道已失效（%s）：按协议不自动重连，请断电复位 PLC 后重启服务",
                target.endpoint, reason,
            )
        if target.lock.acquire(blocking=False):
            try:
                self._close_target(target, reason="通道失效")
            finally:
                target.lock.release()
        # 否则有请求在途：锁持有者返回后 session() 退出，下一次 _ensure_connected
        # 会按 poisoned 直接拒绝；target.client 仍指向已失效的 client，
        # 但 targets()/stats() 都不再把它当成可用连接。

    def _ensure_connected(self, target: _Target) -> None:
        if target.poisoned:
            raise PoolError(
                TE_LINK,
                "%s 通道已失效（%s）：按协议不自动重连，请断电复位 PLC 后重启服务"
                % (target.endpoint, target.poisoned),
            )

        cli = target.client
        if cli is not None:
            if cli.connected:
                if (
                    self._idle_timeout > 0
                    and time.monotonic() - target.last_used > self._idle_timeout
                ):
                    self._close_target(target, reason="空闲超时")
                else:
                    return
            else:
                self._close_target(target)

        now = time.monotonic()
        if now < target.backoff_until:
            raise PoolError(
                TE_LINK,
                "%s 建连冷却中，还剩 %.1fs（connect_backoff_s）"
                % (target.endpoint, target.backoff_until - now),
            )

        target.client = self._open(target)

    # ── 对外入口 ────────────────────────────────────────────────────────
    @contextmanager
    def session(self, host: str, port: int):
        """借出一条已连接且 PING 通过的会话；退出时归还（会话保持常驻）。"""
        host = (host or "").strip()
        port = int(port or 0)
        self._check_target(host, port)
        target = self._target_for(host, port)

        self._reserve(target)
        acquired = False
        try:
            if not target.lock.acquire(timeout=self._queue_timeout):
                raise PoolError(
                    TE_QUEUE_FULL,
                    "%s 排队超时（%.1fs）：PLC 单会话，同一时刻只能有一条命令"
                    % (target.endpoint, self._queue_timeout),
                )
            acquired = True
            # 排队期间别人可能已经把它标记失效，重新判一次。
            self._ensure_connected(target)
            target.requests += 1
            try:
                yield target.client
            finally:
                target.last_used = time.monotonic()
        finally:
            if acquired:
                target.lock.release()
            self._unreserve(target)

    # ── 诊断 ────────────────────────────────────────────────────────────
    def targets(self) -> list:
        """当前**真的连着**且通道未失效的目标 ``(host, port)``。

        关栈下电据此逐个发帧。刻意排除两类目标：
        - 从没连上的（``client is None``）：为下电新建一条连接，在 PLC 已断电或
          停在旧会话时只会卡在握手超时里，把关栈拖住；
        - 已 poisoned 的：通道上的迟到的帧还没读干净，``session()`` 也会直接
          拒绝，发 POWER_OFF 不可能得到可信的确认。
        """
        with self._lock:
            targets = list(self._targets.values())
        return [
            (t.host, t.port) for t in targets
            if t.client is not None and t.client.connected and not t.poisoned
        ]

    def stats(self) -> dict:
        with self._lock:
            targets = list(self._targets.values())
        out = {}
        for t in targets:
            cli = t.client
            out[t.endpoint] = {
                "connected": bool(cli is not None and cli.connected),
                "requests": t.requests,
                "waiters": t.waiters,
                "poisoned": t.poisoned,
            }
        return out

    def close(self) -> None:
        """关闭全部会话。按 0x0A → ACK → FIN 的顺序，PLC 才肯重新监听。

        兜底：2 s 内拿不到某个目标的串行锁（请求卡在 I/O 里）时只裸关 socket，
        不等待、不走握手——关闭流程不允许被一条在途命令卡死。
        """
        with self._lock:
            targets = list(self._targets.values())
            self._targets.clear()
        for t in targets:
            # 有人正在用就等它用完；等不到就裸关 socket，不让关闭流程卡死。
            if t.lock.acquire(timeout=2.0):
                try:
                    self._close_target(t, reason="关闭")
                finally:
                    t.lock.release()
            else:
                cli, t.client = t.client, None
                if cli is not None:
                    try:
                        cli.close()
                    except Exception:  # noqa: BLE001
                        pass


# ── 传输配置 ────────────────────────────────────────────────────────────────
# 清单 config: 里允许出现的传输字段与默认值。**表外的键会被拒绝**：
# 拼错的键静默忽略，会让「我以为配了」一路走到现场。
TRANSPORT_DEFAULTS = {
    "connect_timeout_s": 3.0,
    "io_timeout_s": 3.0,
    "power_timeout_s": 25.0,          # 固件上限 20 s，留余量
    "queue_timeout_s": 5.0,
    "max_queue_depth": 8,
    "idle_timeout_s": 0.0,            # 0 = 常驻（推荐：断开一次就少一次机会）
    "move_speed_mm_s": 200.0,         # 只用于估 MCS 目标的 ACK 超时
    # 已不参与估算：ACS 不再按角度估超时（走 unknown_move_timeout_s）；
    # 此键保留只为兼容旧清单：写了不会报错，也不参与任何计算。
    "move_speed_deg_s": 90.0,
    "home_timeout_s": 120.0,
    "unknown_move_timeout_s": 120.0,  # 与固件 ARM1_tsWaitMov 一致
    "connect_backoff_s": 5.0,
    "reconnect_grace_s": 8.0,
}

_FLOAT_KEYS = tuple(
    k for k in TRANSPORT_DEFAULTS
    if k not in ("max_queue_depth",)
)

# 由 workcell.yaml 提供、不在这里配置的键。传进来直接忽略（不是报错）：
# 目标地址、端口、白名单是部署事实，调用方另行传入。
_IGNORED_KEYS = (
    "allowed_hosts", "default_port", "port", "host",
    "workcell_file", "config_file",
)

# 清单 config: 里的语义字段：由 main.py 解释，不属于传输层。
SEMANTIC_KEYS = (
    "dof", "supports_mcs", "reject_zero_target", "shutdown_power_off",
)

# 清单 config: 里所有由 main.py 解释、不属于传输层的键。
NON_TRANSPORT_KEYS = frozenset(SEMANTIC_KEYS) | frozenset(_IGNORED_KEYS)


def transport_config(cfg: dict, *, ignored=()) -> dict:
    """校验并归一化传输参数。非法值抛 ``ValueError``（由 INIT 转 Err）。

    ``ignored`` 是「归调用方管、这里不管」的键（例如语义字段 dof）：
    它们会被跳过而不是报错。目标地址 / 端口 / 白名单永远不在这里读——它们来自
    ``workcell.yaml``，由调用方另行传入，避免两处各写一半。

    表外的键一律报错：拼错的键静默忽略是最坏的静默失败。
    """
    if not isinstance(cfg, dict):
        raise ValueError("config 必须是映射，收到 %r" % (type(cfg).__name__,))

    passthrough = set(_IGNORED_KEYS) | set(ignored)
    keys = set(cfg) - passthrough
    unknown = sorted(keys - set(TRANSPORT_DEFAULTS))
    if unknown:
        raise ValueError(
            "传输配置里有不认识的键：%s（允许 %s）"
            % ("、".join(unknown), "、".join(sorted(TRANSPORT_DEFAULTS)))
        )

    out = {}
    for key in _FLOAT_KEYS:
        raw = cfg.get(key, TRANSPORT_DEFAULTS[key])
        try:
            val = float(raw)
        except (TypeError, ValueError):
            raise ValueError("%s 必须是数字，收到 %r" % (key, raw)) from None
        if not math.isfinite(val) or val < 0:
            raise ValueError("%s 必须是非负有限数，收到 %r" % (key, raw))
        out[key] = val

    try:
        depth = int(cfg.get("max_queue_depth", TRANSPORT_DEFAULTS["max_queue_depth"]))
    except (TypeError, ValueError):
        raise ValueError("max_queue_depth 必须是整数") from None
    if depth < 1:
        raise ValueError("max_queue_depth 必须 >= 1，收到 %d" % depth)
    out["max_queue_depth"] = depth

    if out["power_timeout_s"] < out["io_timeout_s"]:
        raise ValueError(
            "power_timeout_s(%.1f) 小于 io_timeout_s(%.1f)：POWER_ON 要等 PLC "
            "内部完成，用普通往返超时打必然误判"
            % (out["power_timeout_s"], out["io_timeout_s"])
        )
    if out["home_timeout_s"] <= 0 or out["home_timeout_s"] < out["io_timeout_s"]:
        raise ValueError(
            "home_timeout_s(%.1f) 必须为正且不小于 io_timeout_s(%.1f)"
            % (out["home_timeout_s"], out["io_timeout_s"])
        )
    return out


# ── 门面 ────────────────────────────────────────────────────────────────────
class CassPlc:
    """命令门面。只调 ``plc_sdk`` 的公开 API，不改它。

    提供 read_pos / move / home / power_on / power_off。
    """

    def __init__(self, *, default_port: int, allowed_hosts=(), **transport):
        self.default_port = int(default_port)
        self.allowed_hosts = tuple(allowed_hosts or ())
        self.io_timeout_s = float(transport.get("io_timeout_s", 3.0))
        self.power_timeout_s = float(transport.get("power_timeout_s", 25.0))
        self.move_speed_mm_s = float(transport.get("move_speed_mm_s", 200.0))
        self.home_timeout_s = float(transport.get("home_timeout_s", 120.0))
        self.unknown_move_timeout_s = float(
            transport.get("unknown_move_timeout_s", 120.0)
        )

        self._pool = TargetPool(
            allowed_hosts=self.allowed_hosts,
            connect_timeout=transport.get("connect_timeout_s", 3.0),
            io_timeout=self.io_timeout_s,
            queue_timeout=transport.get("queue_timeout_s", 5.0),
            max_queue_depth=transport.get("max_queue_depth", 8),
            idle_timeout=transport.get("idle_timeout_s", 0.0),
            connect_backoff=transport.get("connect_backoff_s", 5.0),
            reconnect_grace=transport.get("reconnect_grace_s", 8.0),
        )
        # 每个目标最近一次读到的 **MCS** 位置：只用于估 MCS MOVE 的等待上限。
        # ACS（关节角）不写进来——角度与毫米不可比，混用只会估出无意义的超时。
        self._last_pos: dict = {}

    @classmethod
    def from_mapping(cls, cfg: dict, *, default_port: int, allowed_hosts=()) -> "CassPlc":
        """从清单 config: 建实例。

        目标地址 / 端口 / 白名单来自 ``workcell.yaml``（由调用方传入）；
        ``cfg`` 里只认传输调参，其余键交给 ``transport_config`` 判断（未知键报错，
        语义字段由调用方通过 ``ignored`` 显式排除）。
        """
        return cls(
            default_port=default_port,
            allowed_hosts=allowed_hosts,
            **transport_config(cfg or {}),
        )

    # ── 内部 ────────────────────────────────────────────────────────────
    def _endpoint(self, host: str, port: int) -> tuple:
        return (host or "").strip(), int(port or 0) or self.default_port

    def _move_timeout(self, host: str, port: int, coord_system: int, target) -> float:
        """按距离估 MOVE 的等待上限。协议没有速度字段，ACK 在到位后才回。

        只对 MCS 估：MCS 的距离是毫米，有明确的 ``move_speed_mm_s``。ACS 是关节
        角，各关节的角速度不同（``move_speed_deg_s`` 只是个粗略平均），按它估出来
        的超时没有意义，反而可能在慢速关节上误判超时。ACS 直接用固件上限。
        """
        if int(coord_system) != int(conv.MCS):
            return self.unknown_move_timeout_s
        speed = self.move_speed_mm_s
        base = self._last_pos.get((host, port))
        if base is None or speed <= 0:
            return self.unknown_move_timeout_s
        try:
            dist = math.dist(tuple(base[:3]), tuple(target[:3]))
        except (TypeError, ValueError):
            return self.unknown_move_timeout_s
        # ×3 + 15 s：不含加减速，且 ACK 在动作完成后才发。
        return max(30.0, min(self.unknown_move_timeout_s, dist / speed * 3.0 + 15.0))

    def _run(self, host: str, port: int, fn) -> Reply:
        """借一条会话执行 ``fn(client)``；池错误折成 ``Reply``。

        ``plc_sdk`` 用 ``transport_error`` 表达「链路 / 超时 / 坏帧」，这些码
        一旦出现，通道就不再可信：本层把它标记为 poisoned，之后不再自动重连。
        """
        try:
            with self._pool.session(host, port) as cli:
                reply = Reply.from_client(fn(cli))
        except PoolError as exc:
            log.warning("%s:%s %s", host, port, exc)
            return Reply.failure(exc.transport_error, str(exc))
        except ValueError as exc:
            # plc_sdk 的 pack_* 在参数非法时自己会返回 TE_BAD_ARG，
            # 走到这里说明是别的地方抛的（例如非有限数）。
            log.warning("%s:%s %s", host, port, exc)
            return Reply.failure(TE_BAD_ARG, str(exc))

        if reply.transport_error in _CHANNEL_LOST:
            self._pool.poison(host, port, "transport_error=%d" % reply.transport_error)
        return reply

    # ── 命令 ────────────────────────────────────────────────────────────
    def read_pos(self, host, port, coord_system):
        host, port = self._endpoint(host, port)

        def run(cli):
            res = cli.read_pos(coord_system=int(coord_system), coord_type=COORD_TYPE)
            # 只缓存 MCS 读数：它才有「毫米距离」的含义，供 MOVE 估超时。
            # ACS 是关节角，混进来会让下一次 MCS 的估算拿角度当毫米。
            if res.ok and int(coord_system) == int(conv.MCS):
                self._last_pos[(host, port)] = tuple(res.values)
            return res

        return self._run(host, port, run)

    def move(self, host, port, coord_system, values):
        host, port = self._endpoint(host, port)
        target = tuple(float(v) for v in values)
        timeout = self._move_timeout(host, port, coord_system, target)

        def run(cli):
            res = cli.move(
                target, coord_system=int(coord_system), timeout=timeout,
                coord_type=COORD_TYPE,
            )
            if res.ok:
                if int(coord_system) == int(conv.MCS):
                    self._last_pos[(host, port)] = target
                else:
                    # ACS 动作让之前缓存的 MCS 位置失效。留着它，下一次 MCS
                    # 的超时估算会拿一个过期的基准算距离——估小了就是提前
                    # ACK 超时，而 ACK 超时会把目标标记为 poisoned。
                    self._last_pos.pop((host, port), None)
            return res

        return self._run(host, port, run)

    def power_on(self, host, port):
        host, port = self._endpoint(host, port)
        return self._run(
            host, port, lambda cli: cli.power_on(timeout=self.power_timeout_s)
        )

    def power_off(self, host, port):
        host, port = self._endpoint(host, port)
        return self._run(
            host, port, lambda cli: cli.power_off(timeout=self.power_timeout_s)
        )

    def home(self, host, port):
        host, port = self._endpoint(host, port)
        def run(cli):
            # HOME 即使 PLC 报了运动错误也可能改变位置。
            self._last_pos.pop((host, port), None)
            return cli.home(timeout=self.home_timeout_s)
        return self._run(host, port, run)

    # ── 诊断 ────────────────────────────────────────────────────────────
    def stats(self) -> dict:
        return self._pool.stats()

    def targets(self) -> list:
        """本进程建过链的目标 ``(host, port)``。关栈下电据此逐个发帧。"""
        return self._pool.targets()

    def close(self) -> None:
        """释放全部会话。必须走完 0x0A 握手，裸断会让 PLC 卡在旧会话上。"""
        self._pool.close()

    def __repr__(self) -> str:
        return "<CassPlc port=%d allowed_hosts=%r>" % (
            self.default_port, self.allowed_hosts,
        )


def build(cfg, *, default_port: int, allowed_hosts) -> CassPlc:
    """按原语 config 建门面。配置非法时抛 `ValueError`（由 init 转成 Err）。

    目标地址 / 端口 / 白名单来自 ``workcell.yaml``；``cfg`` 里只认传输调参，
    语义字段（dof 等）与部署字段由调用方排除后传入。
    """
    plc = CassPlc.from_mapping(
        cfg, default_port=default_port, allowed_hosts=allowed_hosts,
    )
    log.info("cass_plc 就绪：%r", plc)
    return plc
