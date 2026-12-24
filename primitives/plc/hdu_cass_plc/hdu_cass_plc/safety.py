"""语义层的安全边界：工作空间（笛卡尔长方体限位），在**下发之前**判定。

为什么放在语义层
----------------
PLC 自己会拒「不可达」的目标（回 `plc_status=2`），也会拒关节行程越界，
但**「可达且合法、只是会撞到工位上的东西」对 PLC 来说是完全正常的运动**。
工作面上有什么、夹具多高、电缆会不会被拽——只有知道现场布置的这一层能定，
所以笛卡尔框只能在这里判。它比关节限位更该早拦，因为拦在发帧之前，
轴组一动不动。

只判 MCS 目标
-------------
本层**不做任何运动学计算**：ACS（关节角）目标原样下发给 PLC，由 PLC 的
关节限位判定；工作空间框只对 MCS（笛卡尔）目标生效。

这条边界是有意画在这里的：要把关节角换算成笛卡尔位姿就必须在本层复刻
机型参数（DH / 工具长度 / 轴方向），参数一错，框就整体偏移，而且「看起来
只是限位有 bug」。本层承担不起这个责任面，所以宁可少判一种坐标系，也不做
一份会和真机漂移的正解。需要限制关节角，请用 PLC 侧的关节限位。

边界语义
--------
闭区间 `[min, max]`：`min <= v <= max` 放行。**等于边界值算合规** ——
边界值就是写文件的人填的那个数，「-200 到底算不算」不该藏在代码里。
要留余量就把下限写成 -190，而不是指望实现里有个隐含的 epsilon。
某轴写 `null` 表示该轴不判。

只判「调用方真正指定的分量」
----------------------------
MCS 只给 3 个数时，姿态按 0 补齐，那 3 个姿态轴不参与判定。否则一旦
收窄了姿态限位，连「往上抬 10 mm」这种只改平移的请求都会被补出来的 0 卡住。

数据从哪来
----------
部署仓库根 `config/workcell.yaml` 的 `workspace` 小节，由 `settings.load`
解析成字典后交给 `McsLimits.from_section`。这里不做文件 IO，也不认识 YAML —
判据与格式分开，两半各自能单测。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import conventions as conv
from . import settings


class LimitViolation(ValueError):
    """目标超出工作空间。继承 ValueError，调用方按「发帧前被拒」处理即可。"""

    def __init__(self, violations, origin: str):
        # violations: [(轴名, 目标值, 下限, 上限)]
        self.violations = tuple(violations)
        self.origin = origin
        parts = [
            "%s=%.3f 不在 [%.3f, %.3f]" % (axis, val, lo, hi)
            for axis, val, lo, hi in self.violations
        ]
        super().__init__(
            "目标超出工作空间（%s）：%s。本次未发帧，轴组未动。"
            % (origin, "；".join(parts))
        )

    def detail(self) -> str:
        """一行给契约字段用的短描述（不带「未发帧」这类话）。"""
        return "；".join(
            "%s=%.3f 不在 [%.3f, %.3f]" % (axis, val, lo, hi)
            for axis, val, lo, hi in self.violations
        )


@dataclass(frozen=True)
class McsLimits:
    """一台机器的工作空间（笛卡尔框）。`axes[i]` 对应 `settings.AXES[i]`。"""

    enabled: bool
    axes: tuple            # MCS_DIM 项，每项 None 或 (min, max)
    source: str            # 来自哪份配置，只用于日志

    # ── 构造 ──────────────────────────────────────────────────────────────
    @staticmethod
    def from_section(data: dict, source: str = "<inline>") -> "McsLimits":
        """从 `workspace` 小节的解析结果建实例。缺的轴 = 不限，不补值。"""
        return McsLimits(
            enabled=bool(data.get("enabled", True)),
            axes=tuple(data.get(name) for name in settings.AXES),
            source=source,
        )

    # ── 查询 ──────────────────────────────────────────────────────────────
    @property
    def active(self) -> bool:
        """真的有轴被限住才算生效——全 null 的框等于没框。"""
        return self.enabled and any(bound is not None for bound in self.axes)

    def bounds(self, index: int):
        return self.axes[index]

    def describe(self) -> str:
        if not self.enabled:
            return "未启用（enabled: false，%s）" % self.source
        rows = []
        for name, bound in zip(settings.AXES, self.axes):
            if bound is None:
                continue
            rows.append("%s[%.1f,%.1f]" % (name, bound[0], bound[1]))
        if not rows:
            return "未启用（所有轴都是 null，%s）" % self.source
        return "%s（%s）" % (" ".join(rows), self.source)

    # ── 判据 ──────────────────────────────────────────────────────────────
    @staticmethod
    def command_dims(coord_system: int, given: int):
        """判定哪些分量；返回 ``None`` 表示这一条请求本层不判。

        MCS 给几个数就判几个：给 3 个 → 只判平移；给 6 个 → 全判。
        ACS 不判：本层没有本地正解，关节角原样交给 PLC。
        """
        if coord_system != conv.MCS:
            return None
        if given >= conv.MCS_DIM:
            return tuple(range(conv.MCS_DIM))
        return tuple(range(given))

    def _as_mcs(self, coord_system: int, values) -> tuple:
        """把 MCS 目标补成 MCS_DIM 维位姿；ACS 目标不由本层换算。"""
        if coord_system != conv.MCS:
            raise ValueError("工作空间只判 MCS 目标，收到坐标系 %r" % (coord_system,))
        if len(values) != conv.MCS_DIM:
            raise ValueError(
                "MCS 目标必须补全成 %d 维才能判限位，收到 %d 维"
                % (conv.MCS_DIM, len(values))
            )
        return tuple(float(v) for v in values)

    def check(self, coord_system: int, values, dims=None) -> None:
        """越界抛 `LimitViolation`；不越界静默返回。调用点必须在发帧之前。

        ACS 目标直接放行（见模块说明：本层不做运动学换算）。
        """
        if not self.enabled:
            return
        if coord_system not in (conv.ACS, conv.MCS):
            raise ValueError("未知坐标系: %r" % (coord_system,))
        judged = self.command_dims(coord_system, len(values)) if dims is None else dims
        if judged is None:
            return
        pose = self._as_mcs(coord_system, values)
        origin = "MCS 目标"

        bad = []
        for i in judged:
            bound = self.axes[i]
            if bound is None:
                continue
            val = pose[i]
            if not math.isfinite(val):
                raise ValueError(
                    "%s 的 %s 不是有限值（%r），无法判定限位"
                    % (origin, settings.AXES[i], val)
                )
            lo, hi = bound
            if val < lo or val > hi:
                bad.append((settings.AXES[i], val, lo, hi))
        if bad:
            raise LimitViolation(bad, origin)


def empty() -> McsLimits:
    """什么都不限的实例。给单测与「文件里 enabled: false」的路径用。"""
    return McsLimits(enabled=False, axes=(None,) * conv.MCS_DIM, source="<disabled>")
