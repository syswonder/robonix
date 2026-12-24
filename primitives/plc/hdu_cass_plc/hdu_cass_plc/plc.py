"""语义层到 ``plc_sdk`` 的进程内桥接。

调用链：

    handler -> PlcBridge -> link.CassPlc -> link.TargetPool -> plc_sdk.RobonixClient -> socket

三层各管一件事，不重叠：

| 层 | 管什么 | 不知道什么 |
|---|---|---|
| ``plc_sdk`` | 字节布局、CRC、SEQ、载荷编解码 | 连接管理、业务配置 |
| ``link`` | 串行、白名单、冷却、失效后不重连、超时估算 | 坐标语义 |
| 本模块 | 把 ``plc_sdk.Result`` 改成契约要的形状，收敛错误码 | 协议细节 |

为什么桥接层还要存在（而不是让 main.py 直接调 link）：
1. **返回类型**：``plc_sdk.Result.values`` 是元组，契约里是 ``float64[] position``。
   这里原样带出、不截断：按 ACS/MCS 解释维数是语义层的事。
2. **错误码收敛**：契约对外承诺 0..7 的 ``transport_error``，语义层本地还有
   ``TE_NOT_READY=11``（服务没起来）与 ``TE_LIMIT=12``（超出工作空间，未发帧）。
   8/9/10 保留不复用，免得旧日志被误读。
3. **单实例约束**：PLC 是单会话设计，全进程必须只有一个连接池。
   桥接对象就是那个唯一持有者，``build()`` 只应被调用一次。
"""

from __future__ import annotations

import logging
from dataclasses import dataclass

from . import link
from .plc_sdk import protocol as proto
from .plc_sdk.client import (
    TE_BAD_ARG as _SDK_TE_BAD_ARG,
    TE_BAD_REPLY as _SDK_TE_BAD_REPLY,
    TE_FORBIDDEN as _SDK_TE_FORBIDDEN,
    TE_LINK as _SDK_TE_LINK,
    TE_OK as _SDK_TE_OK,
    TE_QUEUE_FULL as _SDK_TE_QUEUE_FULL,
    TE_SEND as _SDK_TE_SEND,
    TE_TIMEOUT as _SDK_TE_TIMEOUT,
)

log = logging.getLogger("hdu_cass_plc.plc")

# 与 plc_sdk / 协议同义的传输错误码。语义层原样透出，不做二次编码。
# 名字保留语义层的叫法（CONNECT / DENIED / BUSY），值直接取自 plc_sdk，
# 避免两处各写一份数字（那种重复早晚会漂移）。
TE_NONE = _SDK_TE_OK
TE_CONNECT = _SDK_TE_LINK
TE_SEND = _SDK_TE_SEND
TE_TIMEOUT = _SDK_TE_TIMEOUT
TE_BAD_REPLY = _SDK_TE_BAD_REPLY
TE_BUSY = _SDK_TE_QUEUE_FULL
TE_DENIED = _SDK_TE_FORBIDDEN
TE_BAD_ARG = _SDK_TE_BAD_ARG
# 8 / 9 / 10 保留未分配，不要复用。

# 目标超出本层的工作空间（`workcell.yaml` 的 workspace 小节）。**未发帧**。
# 与 TE_BAD_ARG 分开，是因为现场判读完全不同：bad_arg 是「参数形状不对」，
# limit 是「参数没问题、但那个位置会撞」。混成一个码，日志里就分不清
# 「是不是我把单位写错了」。
TE_LIMIT = 12

# 本层自己产生的码：SDK 没初始化好（on_init 失败或已 shutdown）。
# 与链路无关——上层据此区分「服务没起来」和「PLC 连不上」。
TE_NOT_READY = 11

# 这些码说明「链路本身可疑」，此时 powered/homed 的推断值不再可信。
LINK_LOST_CODES = frozenset(
    {TE_CONNECT, TE_SEND, TE_TIMEOUT, TE_BAD_REPLY, TE_NOT_READY}
)

# 语义层固定用 6 维（XYZRxRyRz）——这是**协议线宽**，不是本体关节数。
# 调用方不需要知道「还有 3 维这回事」。
# 值必须与固件 ARM1_tsCoordType 一致，否则 PLC 回 status=1(BAD_ARG)。
CT_XYZ_RX_RY_RZ = int(link.COORD_TYPE)

# PLC 应答 status=0。
ST_OK = proto.STATUS_OK


@dataclass
class Outcome:
    """一条命令的结果，字段与契约应答一一对应。"""

    transport_ok: bool = False
    transport_error: int = TE_NONE
    plc_status: int = -1          # transport_ok=False 时置 -1：PLC 根本没说话
    plc_err: int = 0
    plc_busy: int = 0
    # PLC 原始位置（线上维数，实测 6 个）。截断/解释由语义层按坐标系做：
    # ACS 取前 config.dof 个，MCS 取 6 个。这里**不做截断**——在传输层把
    # 多出来的轴静默丢掉，等于替调用方决定「哪个轴不重要」。
    position: tuple = ()

    @property
    def valid(self) -> bool:
        return self.transport_ok and self.plc_status == ST_OK


def _outcome(res) -> Outcome:
    """``link.Reply`` → ``Outcome``。位置原样带出，按坐标系解释留给语义层。"""
    return Outcome(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
        plc_busy=res.plc_busy,
        position=tuple(res.values),
    )


class PlcBridge:
    """把契约翻译成 SDK 调用。线程安全性由 link 的连接池负责。"""

    def __init__(self, plc: link.CassPlc):
        self._plc = plc

    def read_pos(self, host: str, port: int, coord_system: int) -> Outcome:
        return _outcome(self._plc.read_pos(host, port, coord_system))

    def move(self, host: str, port: int, coord_system: int, values) -> Outcome:
        return _outcome(self._plc.move(host, port, coord_system, values))

    def power_on(self, host: str, port: int) -> Outcome:
        return _outcome(self._plc.power_on(host, port))

    def power_off(self, host: str, port: int) -> Outcome:
        return _outcome(self._plc.power_off(host, port))

    def home(self, host: str, port: int) -> Outcome:
        return _outcome(self._plc.home(host, port))

    def stats(self) -> dict:
        return self._plc.stats()

    def targets(self) -> list:
        """本进程建过链的目标。关栈自动下电要对每个目标各发一帧。"""
        return self._plc.targets()

    def close(self) -> None:
        self._plc.close()


def build(cfg, *, default_port: int, allowed_hosts) -> PlcBridge:
    """按原语 config 建桥。配置非法时抛 `ValueError`（由 init 转成 Err）。

    目标地址 / 端口 / 白名单来自 ``workcell.yaml``；``cfg`` 只含传输调参。
    语义字段（dof / supports_mcs / reject_zero_target）由 main.py 解释，
    这里显式排除，避免它们被当成未知键报错。
    """
    transport_keys = {
        k: v for k, v in (cfg or {}).items()
        if k not in link.NON_TRANSPORT_KEYS
    }
    plc = link.build(
        transport_keys, default_port=default_port, allowed_hosts=allowed_hosts,
    )
    return PlcBridge(plc)
