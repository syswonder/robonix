#!/usr/bin/env python3
"""hdu_cass_plc —— CASS / CODESYS 控制柜的语义层原语。

把控制柜暴露成 5 条契约（get_state / power_on / power_off / move / home）。
**本进程自己持有 PLC socket**：五条命令直接调 ``plc_sdk``（同进程、
无第二个传输进程）。

传输布局（同一份契约可以同时挂两种传输，见 capability.py 的
``_MODE_TRANSPORT_OK``）::

    get_state / move / home   gRPC + MCP（两条都声明，方便确定性客户端与模型各取所需）
    power_on  / power_off    仅 MCP

契约的 ``[mode] type`` 仍然是 ``rpc``：MCP 是**传输**，不是新的模式。
``rbnx codegen --mcp`` 额外生成 ``hdu_cass_plc_mcp`` 类型模块，
``@arm.mcp`` 的处理函数用它做入参/返回值注解（必须恰好一个入参、无 context）。

本原语不假定本体的形状：关节数由清单 ``config.dof`` 决定，关节名按 ``J1..J<dof>``
生成，换本体只改配置、不改代码。MCS 的维度固定为 6，与本体无关。

分层
----
- ``plc_sdk``：AA55 帧、CRC、SEQ、载荷。**标准件，只读不改。**
- ``link``：连接管理（串行、白名单、冷却、失效后不重连、超时估算）。
- 本模块：坐标、单位、状态推断、工作空间判定。
- 上层（skill / agent）：只调这里的契约，看不到协议的任何细节。

六个必须知道的事实（也都是坑）
------------------------------1. 协议里**没有 STOP**。move 一旦下发，软件侧无法中止；power_off 是失能，
   不是急停——失能后重力负载仍可能带来下沉。急停必须走独立硬回路。
2. **没有速度参数**。速度由 PLC 侧常量决定，这里改不了；配置里的速度值
   只用于估算 MCS 目标的 ACK 超时（ACS 直接用固件上限）。`home` 使用独立的 home_timeout_s。
3. `powered` / `homed` 是**推断值**。PLC 只回位置和 busy，不上报使能状态
   与回零状态；这两个字段按本进程内的命令历史推断，进程重启、断链、
   连接级失败都会归零为 false。
4. 本层**不换算坐标**——ACS/MCS 原样透传给 PLC，正解、逆解都在 PLC 里。
   工作空间框只对 MCS 目标生效；ACS 目标走 PLC 自己的关节限位。
5. `move` / `get_state` 的维数是**分层的**：ACS 是 ``config.dof`` 个关节角，
   MCS 是固定 6 个（x,y,z,rx,ry,rz）。线上载荷恒为 6 维（固件按 6 个 int32
   解析，ACS 与 MCS 都一样）：发送时补 0 到 6，接收时按逻辑维数截断。
   MCS 只给 3 个分量时，姿态的 3 个角按 0 补齐——不是「沿用当前位姿」。
6. `home` 调用固件 HOME (0x03)，回零目标和流程由 PLC 决定。

配置分两处，各管各的
--------------------
- **部署仓库根 ``config/workcell.yaml``**：目标地址、白名单、工作空间。
  这台机器的事，换工位只改它。
- **清单 ``config:``**：本实例的行为开关（dof / supports_mcs /
  reject_zero_target）与传输调参。包怎么跑，不是这台机器长什么样。

``workcell.yaml`` 的路径在清单里用 ``workcell_file`` 指定（默认
``config/workcell.yaml``）；相对路径先按**部署仓库根**解析——部署根从包根
逐级向上找、以 ``robonix_manifest*.yaml`` 为标志，而不是靠
``RBNX_INVOCATION_CWD``：后者实测指向包目录，不是 boot 目录。其次按当前
工作目录、包根（单测用）。读不到就启动失败——它装着限位，不能退化成默认值。
"""

from __future__ import annotations

import logging
import os
import threading
import time

from robonix_api import Err, Ok, Primitive

log = logging.getLogger("hdu_cass_plc")

# RBNX_INSTANCE_NAME 由 rbnx boot 注入，等于清单里实例的 name。
INSTANCE = os.environ.get("RBNX_INSTANCE_NAME", "robonix.primitive.hdu_cass_plc")
NS = "robonix/primitive/hdu_cass_plc"

arm = Primitive(id=INSTANCE, namespace=NS)

import hdu_cass_plc_pb2  # noqa: E402  (rbnx codegen 产出，已加进 sys.path)
# MCP 类型由 `rbnx codegen --mcp` 生成到 rbnx-build/codegen/robonix_mcp_types/。
# 它和 pb2 来自同一份 .srv，字段名一一对应——所以下面两个装饰器可以共用
# 同一个「返回字段字典」的核心函数，不写两遍业务逻辑。
from hdu_cass_plc_mcp import (  # noqa: E402
    GetState_Request,
    GetState_Response,
    Home_Request,
    Home_Response,
    Move_Request,
    Move_Response,
    PowerOff_Request,
    PowerOff_Response,
    PowerOn_Request,
    PowerOn_Response,
)

from . import conventions as conv  # noqa: E402
from . import plc, safety, settings  # noqa: E402
from .plc import (  # noqa: E402
    LINK_LOST_CODES,
    TE_BAD_ARG,
    TE_LIMIT,
    TE_NOT_READY,
)

# 配置文件默认名：相对**部署仓库根**（rbnx boot 所在目录）。
DEFAULT_WORKCELL_FILE = "config/workcell.yaml"

# 包根：`hdu_cass_plc/` 的上一级。只用于「配置没给绝对路径、部署根也没有」时
# 的兜底查找，以及单测。
PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

_bridge: "plc.PlcBridge | None" = None
_limits: safety.McsLimits = safety.empty()
# PLC 默认目标（workcell.yaml 的 tcp 小节）。空 host / 0 port 表示还没读配置，
# 此时任何 handler 都过不了 `_guard()`，不会真的拿它去连。
_tcp = settings.TcpTarget("", 0)
_cfg: dict = {}
_lock = threading.Lock()
_state = {"powered": False, "homed": False}


# ── 小工具 ──────────────────────────────────────────────────────────────────
def _b(cfg: dict, key: str, default: bool) -> bool:
    return settings.bool_value(cfg.get(key, default), "config." + key)


def _dof(cfg: dict) -> int:
    """本体的关节数，来自清单 ``config.dof``。**必填，无默认**。

    为什么不给默认值：dof 决定 ACS 请求的长度与 ``get_state`` 截断的位置。
    猜错不会报错，只会把「第 4 个轴」当成不存在的轴丢掉，或者把请求拒掉。
    这类静默不一致比启动失败难查得多，所以缺失 / 非法一律让 INIT 失败。

    上限是 :data:`conv.WIRE_DIM`（6）：固件按 6 个 int32 解析载荷，多于 6 的轴
    没有协议位置可放。要支持更多轴必须先改协议。
    """
    if "dof" not in cfg:
        raise ValueError(
            "缺少 config.dof：本体的关节数必须显式配置（1..%d）" % conv.WIRE_DIM
        )
    raw = cfg.get("dof")
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError("config.dof 必须是整数，收到 %r" % (raw,))
    try:
        dof = int(raw)
    except (TypeError, ValueError, OverflowError):
        raise ValueError("config.dof 必须是整数，收到 %r" % (raw,)) from None
    if raw != dof:  # 非有限数（NaN/inf）在此为 False，也一并拒绝
        raise ValueError("config.dof 必须是整数，收到 %r" % (raw,))
    if not 1 <= dof <= conv.WIRE_DIM:
        raise ValueError(
            "config.dof 必须在 1..%d 之间（协议线宽），收到 %d" % (conv.WIRE_DIM, dof)
        )
    return dof


def _joint_names(dof: int) -> list:
    """日志用的关节名：J1..J<dof>。纯展示，不参与任何编解码。"""
    return ["J%d" % i for i in range(1, dof + 1)]


def _target(request) -> tuple:
    """解析这一条请求要打给谁。

    请求里的 target_host / target_port **优先**；留空（host="" / port=0）时
    回落到配置文件里的 tcp 目标。留空 = 「用这台机器配的那个柜子」，
    这样上层脚本不用各自维护一份 IP。两份都不给才会在下游变成 bad_arg。
    """
    host = str(getattr(request, "target_host", "") or "").strip() or _tcp.host
    port = int(getattr(request, "target_port", 0) or 0) or _tcp.port
    return host, port


def _coord_system(request) -> int:
    """解析并校验 coord_system；MCS 还要看本实例是否声称支持。"""
    cs = conv.parse_coord_system(request.coord_system)
    if cs == conv.MCS and not _cfg.get("supports_mcs", True):
        raise ValueError("本实例配置 supports_mcs=false，拒绝 MCS 请求")
    return cs


def _config_path(cfg: dict) -> str:
    """定位 ``workcell.yaml``。

    解析顺序见 :func:`settings.config_candidates`：绝对路径 → 部署仓库根
    （从包根向上找 ``robonix_manifest*.yaml``）→ ``RBNX_INVOCATION_CWD`` →
    当前工作目录 → 包根。

    为什么不是只认 ``RBNX_INVOCATION_CWD``：``rbnx boot`` 实测把这个变量设成
    **包目录**（清单里 ``path:`` 解析出来的那个），不设成 boot 目录，所以
    只信它会永远找不到部署仓库根的 ``config/workcell.yaml``。向上找清单文件
    对 ``path:`` / ``url:`` 两种部署都成立。

    找不到就抛错、让 INIT 失败——这份文件里装着工作空间限位，**不能**
    退化成「不限位」：一个写错的路径如果在运行期表现为「一切照常、
    只是配置没生效」，那是这套系统里最难发现的一类故障。
    """
    raw = str(cfg.get("workcell_file") or DEFAULT_WORKCELL_FILE).strip()
    cands = settings.config_candidates(raw, PKG_ROOT)
    for path in cands:
        if os.path.isfile(path):
            return path
    raise ValueError(
        "找不到工位配置 %r（已查：%s）。配置读不到就不启动，不会退化成默认值。"
        % (raw, "、".join(cands))
    )


def _guard() -> bool:
    if _bridge is None:
        log.error("原语未初始化：SDK 未建立，检查 on_init 是否被调用")
        return False
    return True


def _record(**kwargs) -> None:
    with _lock:
        _state.update(kwargs)


# PLC 固件的 status=4（ARM1_tsAckSt := 4）只在两种情况出现：
#   NOT ARM1_powerDone   —— 没使能
#   NOT ARM1_RAP_Valid   —— 运动学参数没就绪
# 两种情况都意味着「现在不能动」，所以它比 transport_error 更有信息量：
# 这是一次**设备侧**的证据，说明推断出来的 powered 是错的。
PLC_NOT_READY = 4


def _note_plc_status(status: int) -> None:
    """用 PLC 的应答纠正推断状态。

    status=4 = 「不可用」，来源有两种：未使能、或运动学参数未就绪。
    这里一律按「未就绪」处理，把 powered 也置 False，是**保守**而非精确：
    若实际是「已使能但 RAP 无效」，这次纠正就是个假阴性，代价是上层会再发
    一次 power_on —— 固件里已使能时 power_on 立即回 status=0，无副作用。
    反过来保守错在「说是已使能、其实不能动」，那会让上层直接把运动指令发下去。
    """
    if status != PLC_NOT_READY:
        return
    with _lock:
        if _state["powered"]:
            log.warning("PLC 回 status=4（未使能或运动学未就绪），powered 归零待复核")
        _state["powered"] = False
        _state["homed"] = False


def _note_link(code: int) -> None:
    """连接级失败之后，powered/homed 的推断值不再可信，归零。

    只对「链路可疑」的码生效：busy / denied / bad_arg 说明链路是好的，
    不能因为一次排队超时就把「已使能」抹成 false。
    """
    if code not in LINK_LOST_CODES:
        return
    with _lock:
        if _state["powered"] or _state["homed"]:
            log.warning("链路级失败(transport_error=%d)：powered/homed 推断值归零", code)
        _state["powered"] = False
        _state["homed"] = False


def _powered() -> bool:
    with _lock:
        return _state["powered"]


def _homed() -> bool:
    with _lock:
        return _state["homed"]


# ── 契约实现 ────────────────────────────────────────────────────────────────
# 五条契约的核心逻辑各写一次，返回「应答字段字典」。两个传输层只是把同一份
# 字典塞进各自的应答类型：
#
#   gRPC  hdu_cass_plc_pb2.Xxx_Response(**fields)
#   MCP   Xxx_Response(**fields)            ← codegen 的 dataclass
#
# 这样 gRPC 与 MCP 的行为不可能漂移——字段名本来就来自同一份 .srv。

def _get_state_fields(request) -> dict:
    """读回指定坐标系下的实际位置。valid 为 true 时 position 才有意义。

    PLC 固件按 6 维回位置（协议线宽 ``WIRE_DIM``）。本层按坐标系截断：
    ACS 只返回 ``config.dof`` 个关节角，MCS 返回全部 6 个。
    """
    if not _guard():
        return dict(
            transport_ok=False, transport_error=TE_NOT_READY, plc_status=-1, valid=False,
            powered=_powered(), homed=_homed(),
        )
    host, port = _target(request)
    try:
        cs = _coord_system(request)
    except ValueError as exc:
        log.warning("拒绝 get_state（参数非法，未发帧）: %s", exc)
        return dict(
            transport_ok=False, transport_error=TE_BAD_ARG, plc_status=-1, valid=False,
            powered=_powered(), homed=_homed(),
        )

    res = _bridge.read_pos(host, port, cs)

    _note_link(res.transport_error)
    _note_plc_status(res.plc_status)
    valid = bool(res.transport_ok and res.plc_status == 0)
    if not valid:
        log.warning(
            "get_state %s:%d %s -> te=%d plc_status=%d plc_err=%d",
            host, port, conv.COORD_SYSTEM_NAMES[cs],
            res.transport_error, res.plc_status, res.plc_err,
        )
    dim = _cfg["dof"] if cs == conv.ACS else conv.MCS_DIM
    return dict(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
        busy=res.plc_busy,
        valid=valid,
        # 失败时 position 为空：valid=false 时调用方不该解析它。
        position=list(conv.from_wire(res.position, dim)) if valid else [],
        powered=_powered(),
        homed=_homed(),
    )


def _move_fields(request) -> dict:
    """在 ACS 或 MCS 下移动到目标，阻塞到轴组到位。

    位置是变长的：ACS 必须 ``config.dof`` 个；MCS 给 3 个（只改平移）或 6 个
    （连姿态）。MCS 只给 3 个时，缺的三个姿态角**按 0 补齐**——不是「沿用当前
    姿态」：本层不再多发一帧 READ_POS，没给的姿态就是 0。

    发帧前会拦三类目标，全部返回 `transport_ok=false` 且轴组不动：
    长度不对/NaN（bad_arg）、全零（bad_arg）、超出工作空间（limit）。
    关节行程不拦——那是 PLC 的职责，越界会回 plc_status=2。

    工作空间框只对 MCS 目标生效：本层不做运动学换算，ACS 目标原样下发，
    由 PLC 的关节限位判定。「用关节角绕过笛卡尔限位」这一点本层不负责堵。
    """
    if not _guard():
        return dict(
            transport_ok=False, transport_error=TE_NOT_READY, plc_status=-1, elapsed_s=0.0,
        )
    started = time.monotonic()
    host, port = _target(request)

    try:
        cs = _coord_system(request)
        given = conv.position(request, cs, _cfg["dof"])
        if _cfg.get("reject_zero_target", True) and all(v == 0.0 for v in given):
            raise ValueError(
                "目标全为 0 被拒绝：这通常是「字段没填」而不是「回到零位」。"
                "真的要走到全零位请用 home，或在 config 里关掉 reject_zero_target"
            )

        # 只判调用方真正指定的分量：3 维目标不拿补出来的 0 去撞姿态限位。
        # check() 要求 MCS 位姿是完整的 6 维，所以先把 3 个平移补 0 到 6 再交过去；
        # 判定哪些轴由命令长度（dims）决定，补出来的 0 不参与。ACS 目标由
        # command_dims 返回 None，check 直接放行。
        _limits.check(
            cs, conv.to_wire(given), safety.McsLimits.command_dims(cs, len(given))
        )

        # 线上恒 6 维：ACS 的 dof 个关节、MCS 只给的 3 个平移，都在这里补 0。
        target = conv.to_wire(given)
        filled = cs == conv.MCS and len(given) < conv.MCS_DIM
    except safety.LimitViolation as exc:
        log.warning("拒绝 move（超出工作空间，未发帧）: %s", exc)
        return dict(
            transport_ok=False, transport_error=TE_LIMIT, plc_status=-1, elapsed_s=0.0,
            limit_detail=exc.detail(),
        )
    except ValueError as exc:
        log.warning("拒绝 move（未发帧）: %s", exc)
        return dict(
            transport_ok=False, transport_error=TE_BAD_ARG, plc_status=-1, elapsed_s=0.0,
        )

    res = _bridge.move(host, port, cs, target)

    elapsed = time.monotonic() - started
    _note_link(res.transport_error)
    _note_plc_status(res.plc_status)
    if res.transport_ok and res.plc_status == 0:
        # 到位后已离开回零位，「已回零」推断失效。
        _record(homed=False)
    log.info(
        "move %s:%d %s -> te=%d plc_status=%d plc_err=%d (%.2fs)%s",
        host, port, conv.describe(cs, given, _cfg["dof"]),
        res.transport_error, res.plc_status, res.plc_err, elapsed,
        "（未给姿态，按 0 补齐）" if filled else "",
    )
    return dict(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
        elapsed_s=elapsed,
    )


def _power_on_fields(request) -> dict:
    """上电并使能。⚠ 使能瞬间抱闸松开，垂直轴可能下沉。"""
    if not _guard():
        return dict(
            transport_ok=False, transport_error=TE_NOT_READY, plc_status=-1,
        )
    host, port = _target(request)
    res = _bridge.power_on(host, port)

    _note_link(res.transport_error)
    _note_plc_status(res.plc_status)
    if res.transport_ok and res.plc_status == 0:
        # 重新使能后 PLC 的回零状态不可知，按保守处理。
        _record(powered=True, homed=False)
    log.info("power_on %s:%d -> te=%d plc_status=%d plc_err=%d",
             host, port, res.transport_error, res.plc_status, res.plc_err)
    return dict(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
    )


def _power_off_fields(request) -> dict:
    """下电并失能。⚠ 不是急停；失能后垂直轴可能下坠。"""
    if not _guard():
        return dict(
            transport_ok=False, transport_error=TE_NOT_READY, plc_status=-1,
        )
    host, port = _target(request)
    res = _bridge.power_off(host, port)

    _note_link(res.transport_error)
    _note_plc_status(res.plc_status)
    if res.transport_ok and res.plc_status == 0:
        _record(powered=False, homed=False)
    log.info("power_off %s:%d -> te=%d plc_status=%d plc_err=%d",
             host, port, res.transport_error, res.plc_status, res.plc_err)
    return dict(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
    )


def _home_fields(request) -> dict:
    """Execute native CASS HOME; the PLC defines the home pose and sequence."""
    if not _guard():
        return dict(
            transport_ok=False, transport_error=TE_NOT_READY, plc_status=-1, elapsed_s=0.0,
        )
    host, port = _target(request)
    started = time.monotonic()
    res = _bridge.home(host, port)

    elapsed = time.monotonic() - started
    _note_link(res.transport_error)
    _note_plc_status(res.plc_status)
    if res.transport_ok and res.plc_status == 0:
        _record(homed=True)
    log.info("home %s:%d native HOME -> te=%d plc_status=%d plc_err=%d (%.2fs)",
             host, port,
             res.transport_error, res.plc_status, res.plc_err, elapsed)
    return dict(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
        busy=res.plc_busy,
        elapsed_s=elapsed,
    )


# ── gRPC 传输（get_state / move / home 保留）────────────────────────────────
# 包装函数保留一行 docstring：@arm.grpc 用它作为 Atlas 里该能力的描述。
@arm.grpc(NS + "/get_state")
def get_state(request, context):
    """读实测位置：ACS 关节角（度）或 MCS 位姿（x,y,z mm + rx,ry,rz 度）。"""
    return hdu_cass_plc_pb2.GetState_Response(**_get_state_fields(request))


@arm.grpc(NS + "/move")
def move(request, context):
    """移动到 ACS 或 MCS 目标，阻塞到到位；MCS 越界在发帧前拒绝。"""
    return hdu_cass_plc_pb2.Move_Response(**_move_fields(request))


@arm.grpc(NS + "/home")
def home(request, context):
    """轴组回零，阻塞到完成。回零位姿与流程由 PLC 决定。"""
    return hdu_cass_plc_pb2.Home_Response(**_home_fields(request))


# ── MCP 传输（五条全部提供）─────────────────────────────────────────────────
# MCP handler 恰好一个入参、无 context；入参与返回值都必须标注 codegen 类型，
# 否则 `mcp_contract` 在 import 期就抛 TypeError。tool 名由契约 ID 的末段决定，
# 所以同一个 contract_id 挂两种传输不会撞名（Atlas 的键含 transport）。
@arm.mcp(NS + "/get_state")
def get_state_mcp(req: GetState_Request) -> GetState_Response:
    """读实测位置：ACS 关节角（度）或 MCS 位姿（x,y,z mm + rx,ry,rz 度）。"""
    return GetState_Response(**_get_state_fields(req))


@arm.mcp(NS + "/move")
def move_mcp(req: Move_Request) -> Move_Response:
    """移动到 ACS 或 MCS 目标，阻塞到到位；MCS 越界在发帧前拒绝。"""
    return Move_Response(**_move_fields(req))


@arm.mcp(NS + "/home")
def home_mcp(req: Home_Request) -> Home_Response:
    """轴组回零，阻塞到完成。回零位姿与流程由 PLC 决定。"""
    return Home_Response(**_home_fields(req))


@arm.mcp(NS + "/power_on")
def power_on_mcp(req: PowerOn_Request) -> PowerOn_Response:
    """伺服使能（抱闸松开，垂直轴可能下沉）；最长等 PLC 内部 20 s。"""
    return PowerOn_Response(**_power_on_fields(req))


@arm.mcp(NS + "/power_off")
def power_off_mcp(req: PowerOff_Request) -> PowerOff_Response:
    """伺服下电失能。不是急停；失能后垂直轴可能下坠。"""
    return PowerOff_Response(**_power_off_fields(req))


# ── 生命周期 ────────────────────────────────────────────────────────────────
@arm.on_init
def init(cfg):
    """读工位配置（workcell.yaml）并建 SDK。**不主动连任何设备**。

    连接池在第一次请求时才建连——boot 阶段 PLC 可能还没上电，
    预连只会在日志里刷错误，并给 PLC 的 backlog 塞一个无用的 SYN。
    """
    global _bridge, _cfg, _limits, _tcp

    try:
        dof = _dof(cfg)
        workcell_path = _config_path(cfg)
        semantic_cfg = {
            "dof": dof,
            "joint_names": _joint_names(dof),
            "supports_mcs": _b(cfg, "supports_mcs", True),
            # 全零目标默认拒绝：agent 构造的空请求会变成「走到全零位」，
            # 这是这套系统里最容易发生的危险误动作。
            "reject_zero_target": _b(cfg, "reject_zero_target", True),
            # 关栈时先给每个建过链的目标发 POWER_OFF 再关会话。默认开：
            # 「停止 Robonix」之后伺服还带着电，下次人接触轴组时它仍是使能状态。
            # 代价是失能瞬间垂直轴可能下沉——这是 power_off 本身的性质，不是本开关
            # 引入的；不想要就在清单里写 false（见 config.spec）。
            "shutdown_power_off": _b(cfg, "shutdown_power_off", True),
        }
    except ValueError as exc:
        return Err(str(exc))

    _cfg = semantic_cfg

    # 工位配置：目标地址 + 工作空间。
    # 读不到 / 读不懂都让 INIT 失败（fail-closed）。
    try:
        data = settings.load(workcell_path)
        tcp = settings.tcp_target(data, source=workcell_path)
        limits = safety.McsLimits.from_section(
            settings.section(data, "workspace", workcell_path),
            source="%s#workspace" % workcell_path,
        )
    except ValueError as exc:
        return Err("工位配置不可用：%s" % exc)
    _tcp, _limits = tcp, limits

    if not _limits.active:
        log.warning(
            "工作空间未生效（%s）：move 只会做参数校验，不会拦任何位置。"
            "现场部署请在 workcell.yaml 的 workspace 小节填上工位边界。",
            _limits.describe(),
        )

    _record(powered=False, homed=False)

    # 传输参数（各项超时）在这里校验，非法值变成 INIT 失败而不是运行时。
    # 端口、默认目标、白名单三者都来自 workcell.yaml，清单里不再各留一份。
    if cfg.get("allowed_hosts"):
        # 老部署件（清单里还有白名单）会让人以为自己改的那行在生效。
        log.warning(
            "清单里的 allowed_hosts %s 已不生效：白名单现在只在 workcell.yaml "
            "的 tcp.allowed_hosts 里定义，请把清单里那段删掉。",
            cfg.get("allowed_hosts"),
        )
    if cfg.get("default_port"):
        log.warning(
            "清单里的 default_port 已不生效：端口只在 workcell.yaml 的 tcp.port 里定义。"
        )
    try:
        _bridge = plc.build(
            cfg,
            default_port=tcp.port,
            allowed_hosts=settings.merged_allowed_hosts(tcp),
        )
    except ValueError as exc:
        return Err("传输配置非法：%s" % exc)

    log.info(
        "hdu_cass_plc 就绪：dof=%d joints=%s 线上维数=%d MCS=%s 全零目标=%s 目标=%s "
        "白名单=%s 工作空间=%s 回零=PLC原生HOME",
        _cfg["dof"],
        ",".join(_cfg["joint_names"]),
        conv.WIRE_DIM,
        "允许" if _cfg["supports_mcs"] else "禁用",
        "拒绝" if _cfg["reject_zero_target"] else "放行",
        tcp.endpoint,
        "不限" if not tcp.allowed_hosts else ",".join(tcp.allowed_hosts),
        _limits.describe(),
    )
    return Ok()


@arm.on_shutdown
def shutdown():
    """先给本进程建过链的目标各发一次 POWER_OFF，再释放会话。

    关栈（``Ctrl-C`` / ``rbnx shutdown``）之后伺服如果还带着电，轴组就一直保持在
    使能状态：现场再碰它、或者下次 boot 之前手动干预，都少了一层「已经失能」的
    保证。所以这里默认先下电（``shutdown_power_off``，见 config.spec）。

    两个必须写清楚的边界：

    - **不是急停，也不会「先停再下电」**。协议里没有 STOP，这里能做的只有
      失能；正在执行的运动不会因此被中止，失能后垂直轴可能下沉。所以关栈之前
      应当已经没有任何运动在途——这是流程要求，不是本函数能保证的。
    - **只对本进程真的连过的目标发帧**。为了「关栈时下电」而去新建一条连接，
      在 PLC 已经断电 / 停在旧会话的情况下只会卡在握手超时里，把关栈拖住。
      没连过的目标不该被当成是我们使能的。

    单目标最长等 ``power_timeout_s``（25 s，固件等 ``powerDone`` 的上限）。
    失败只记日志、不抛：关闭流程必须走完，否则真正的 0x0A 会话关闭也做不成。
    """
    global _bridge
    if _bridge is None:
        return Ok()

    if _cfg.get("shutdown_power_off", True):
        for host, port in _bridge.targets():
            try:
                res = _bridge.power_off(host, port)
            except Exception as exc:  # noqa: BLE001  关闭流程不允许抛
                log.error("shutdown: 下电 %s:%d 失败（继续关会话）：%s", host, port, exc)
                continue
            if res.transport_ok and res.plc_status == 0:
                _record(powered=False, homed=False)
                log.info("shutdown: 已下电 %s:%d", host, port)
            else:
                # 常见原因：PLC 已断电 / 通道失效 / 从未使能。不会重试——
                # 关栈没有「等一下再试」的时间预算，要下电请走 MCP 的 power_off。
                log.warning(
                    "shutdown: 下电 %s:%d 未确认（te=%d plc_status=%d plc_err=%d）",
                    host, port, res.transport_error, res.plc_status, res.plc_err,
                )

    log.info("shutdown: 释放 %d 个目标会话", len(_bridge.stats()))
    _bridge.close()
    _bridge = None
    return Ok()


if __name__ == "__main__":
    arm.run()
