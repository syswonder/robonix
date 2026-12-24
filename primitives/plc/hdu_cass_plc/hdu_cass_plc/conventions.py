"""语义层的坐标与单位约定。

这些常量既是代码事实，也是契约注释的来源。改这里等于改协议，必须同步改
`capabilities/lib/hdu_cass_plc/srv/*.srv` 的注释与包内 `README.md` / `CAPABILITY.md`。

坐标系统
--------
ACS (0)：关节空间，`dof` 个轴，单位度。`dof` 由清单 `config.dof` 给出，
顺序就是 p1..p<dof>。
MCS (1)：x,y,z (mm) + rx,ry,rz (度)，基座系，维度固定 `MCS_DIM = 6`。

三个维数必须分开
----------------
``dof``        ACS 的逻辑维数：本体有几个关节。换本体改配置。
``MCS_DIM``    MCS 的逻辑维数：恒为 6（x,y,z,rx,ry,rz），与本体无关。
``WIRE_DIM``   协议线上载荷的维数：恒为 6。PLC 固件按 6 个 int32 解析，
               **这是现有协议的缺陷**——ACS 与 MCS 都被当成 6 维。

因此本层在两个方向上做转换：

- **发送**：逻辑值补 0 到 ``WIRE_DIM`` 再交给 PLC（见 :func:`to_wire`）。
- **接收**：PLC 回的 6 个值按逻辑维数截断（见 :func:`from_wire`）。

``dof`` 不能超过 ``WIRE_DIM``：装不进 6 个 int32 的载荷，要支持更多轴只能改协议。

姿态
----
欧拉角顺序 xyz，绕**基座固定轴**依次旋转，即

    R = Rz(rz) · Ry(ry) · Rx(rx)

等价于常见的 RPY(rx, ry, rz)。坐标换算（正解 / 逆解）都在 PLC 里完成，
本层只负责校验长度与有限性。
"""

from __future__ import annotations

import math

# 逻辑维数：MCS 恒为 6，与本体无关。
MCS_DIM = 6

# 协议线上载荷维数：固件按 6 个 int32 解析，ACS / MCS 都一样。
# 改动这个值等于改协议，必须与 PLC 固件同步。
WIRE_DIM = 6

ACS = 0
MCS = 1

COORD_SYSTEM_NAMES = {ACS: "ACS", MCS: "MCS"}

POSITION_UNIT = "deg"
MCS_LINEAR_UNIT = "mm"
MCS_ANGULAR_UNIT = "deg"

EULER_ORDER = "xyz"
POSE_FRAME = "base"


def parse_coord_system(raw) -> int:
    """把请求里的 coord_system 解成 0/1，其余一律拒绝。

    这里刻意不做「不认识就当 ACS」的兜底：把笛卡尔目标当成关节角下发，
    是这套系统里后果最严重的一类错误，宁可返回参数错误也不能猜。
    """
    try:
        val = int(raw)
    except (TypeError, ValueError):
        raise ValueError("coord_system 必须是 0(ACS) 或 1(MCS)，收到 %r" % (raw,))
    if val not in (ACS, MCS):
        raise ValueError("coord_system 只能是 0(ACS) 或 1(MCS)，收到 %d" % val)
    return val


MCS_TARGET_DIMS = (3, MCS_DIM)


def position(request, coord_system: int, dof: int) -> tuple:
    """取请求里的变长位置并校验：ACS 必须 ``dof`` 个，MCS 必须 3 或 6 个。

    为什么长度也在这里校验：3 个数和 6 个数在 MCS 下是**两种不同语义**
    （只改平移 / 连姿态一起改），长度写错不会报错，只会做另一件事。
    与其让它走到「姿态补 0」那条路上，不如在这里拒掉。

    NaN/Inf 一并拒：它们会让帧本身变成废数据，也会让限位判断失效
    （任何比较都返回 False，等于**绕过**限位）。
    """
    raw = getattr(request, "position", None)
    if raw is None:
        raise ValueError("请求缺少 position 字段")
    try:
        vals = tuple(float(v) for v in raw)
    except (TypeError, ValueError):
        raise ValueError("position 必须是数字序列，收到 %r" % (list(raw),))

    if coord_system == ACS:
        if len(vals) != dof:
            raise ValueError(
                "ACS 目标必须正好 %d 个关节角（config.dof），收到 %d 个"
                % (dof, len(vals))
            )
    elif len(vals) not in MCS_TARGET_DIMS:
        raise ValueError(
            "MCS 目标必须是 3 个（只给 x,y,z，姿态按 0 补齐）或 %d 个，收到 %d 个"
            % (MCS_DIM, len(vals))
        )

    for i, val in enumerate(vals):
        if not math.isfinite(val):
            raise ValueError("position[%d] 不是有限值: %r" % (i, val))
    return vals


def to_wire(values) -> tuple:
    """把逻辑位置补 0 到协议线宽 ``WIRE_DIM``。

    ACS 的 ``dof`` 个关节、MCS 只给了 3 个的平移目标，都要在这里补齐：
    固件按 6 维解析载荷，短帧会被回 ``status=1(BAD_ARG)``。
    超长直接拒绝——多出来的轴没有协议位置可放。
    """
    vals = tuple(float(v) for v in values)
    if len(vals) > WIRE_DIM:
        raise ValueError(
            "位置 %d 维超出协议线宽 %d，无法编码" % (len(vals), WIRE_DIM)
        )
    return vals + (0.0,) * (WIRE_DIM - len(vals))


def from_wire(values, dim: int) -> tuple:
    """把 PLC 回的线上位置截断到逻辑维数 ``dim``。"""
    vals = tuple(float(v) for v in values)
    return vals[:dim]


def describe(coord_system: int, values, dof: int | None = None) -> str:
    """给日志用的一行描述。

    ``dof`` 为 None 时 ACS 按实际给的长度打印（单测 / 调试用）；生产路径应传入
    配置里的 ``dof``。MCS 只给 3 个数时标出「姿态按 0 补齐」。
    """
    if coord_system == MCS:
        vals = tuple(values)
        text = "MCS x=%.3f y=%.3f z=%.3f" % vals[:3]
        if len(vals) >= MCS_DIM:
            text += " rx=%.3f ry=%.3f rz=%.3f" % vals[3:MCS_DIM]
        else:
            text += "（未给姿态，按 0 补齐）"
        return text + " (mm,deg)"

    vals = tuple(values)
    n = len(vals) if dof is None else min(dof, len(vals))
    return "ACS " + " ".join("%.3f" % v for v in vals[:n]) + " (deg)"
