"""工作空间判据：框内/框外、闭区间、部分分量、ACS 不参与判定。

文件格式（小节、缩进、类型、必填项）在 `tests/test_settings.py`；这里只测
「给定一个框，某个目标该不该放行」。两半分开的理由：格式错了要改文件，
判据错了要改代码，混在一起时现场分不清是哪种。

判据的错法有两种，方向相反，都要钉住：
- 该拦的没拦（越界目标发下去了）；
- 合法的动不了（比如姿态限位把「只改平移」的请求卡死）。
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hdu_cass_plc import conventions as conv  # noqa: E402
from hdu_cass_plc import safety  # noqa: E402

HOME_MCS = (0.0, 635.0, 409.0, 180.0, 0.0, 90.0)


def _box(**kwargs) -> safety.McsLimits:
    data = {"enabled": True}
    data.update(kwargs)
    return safety.McsLimits.from_section(data, source="<test>")


class TestBox(unittest.TestCase):
    def test_home_passes(self):
        _box(x=(-700.0, 700.0), z=(-200.0, 1150.0)).check(conv.MCS, HOME_MCS)

    def test_below_floor_rejected(self):
        with self.assertRaises(safety.LimitViolation) as ctx:
            _box(z=(-200.0, 1150.0)).check(conv.MCS, (0.0, 635.0, -260.0, 180.0, 0.0, 90.0))
        self.assertIn("z=", str(ctx.exception))
        self.assertIn("-260.000", ctx.exception.detail())

    def test_closed_interval_boundary_passes(self):
        # 闭区间：写 -200 就是「-200 也允许」。要余量请写 -190。
        _box(z=(-200.0, 1150.0)).check(conv.MCS, (0.0, 635.0, -200.0, 180.0, 0.0, 90.0))

    def test_just_below_boundary_rejected(self):
        with self.assertRaises(safety.LimitViolation):
            _box(z=(-200.0, 1150.0)).check(
                conv.MCS, (0.0, 635.0, -200.001, 180.0, 0.0, 90.0)
            )

    def test_above_ceiling_rejected(self):
        with self.assertRaises(safety.LimitViolation) as ctx:
            _box(x=(-700.0, 700.0)).check(conv.MCS, (800.0, 0.0, 300.0, 180.0, 0.0, 90.0))
        self.assertIn("x=", ctx.exception.detail())

    def test_multiple_violations_listed(self):
        box = _box(x=(-100.0, 100.0), z=(-200.0, 1150.0))
        with self.assertRaises(safety.LimitViolation) as ctx:
            box.check(conv.MCS, (800.0, 0.0, -300.0, 180.0, 0.0, 90.0))
        self.assertEqual(len(ctx.exception.violations), 2)

    def test_disabled_checks_nothing(self):
        box = safety.McsLimits.from_section(
            {"enabled": False, "z": (-200.0, 1150.0)}, source="<test>"
        )
        self.assertFalse(box.active)
        box.check(conv.MCS, (0.0, 0.0, -9999.0, 0.0, 0.0, 0.0))

    def test_all_null_is_not_active(self):
        # 全是 null 的框等于没框。
        self.assertFalse(_box().active)

    def test_missing_axis_means_unbounded(self):
        self.assertIsNone(_box(x=(-1.0, 1.0)).bounds(2))

    def test_unknown_coord_system_rejected(self):
        with self.assertRaises(ValueError):
            _box(x=(-1.0, 1.0)).check(2, HOME_MCS)

    def test_nan_target_rejected(self):
        # NaN 参与比较恒为 False，会**绕过**限位，必须单独拦。
        with self.assertRaises(ValueError):
            _box(x=(-700.0, 700.0)).check(
                conv.MCS, (float("nan"), 0.0, 300.0, 180.0, 0.0, 90.0)
            )

    def test_violation_is_value_error(self):
        # 语义层靠这个继承关系把它和参数错误分开处理（te=12 / te=7）。
        self.assertTrue(issubclass(safety.LimitViolation, ValueError))


class TestCommandDims(unittest.TestCase):
    """只判调用方真正指定的分量：3 维 MCS 目标不该被当前姿态卡住。"""

    def test_mcs_partial_judges_translation_only(self):
        box = _box(x=(-700.0, 700.0), ry=(-10.0, 10.0))
        # 姿态 ry=90 越界，但这 3 个分量是「未给、按 0 补齐」，不该参与判定。
        target = (0.0, 635.0, 409.0, 180.0, 90.0, 90.0)
        dims = safety.McsLimits.command_dims(conv.MCS, 3)
        box.check(conv.MCS, target, dims)

    def test_same_target_rejected_when_full_pose(self):
        box = _box(x=(-700.0, 700.0), ry=(-10.0, 10.0))
        target = (0.0, 635.0, 409.0, 180.0, 90.0, 90.0)
        dims = safety.McsLimits.command_dims(conv.MCS, 6)
        with self.assertRaises(safety.LimitViolation):
            box.check(conv.MCS, target, dims)

    def test_acs_not_judged(self):
        # ACS 不由本层判定：关节限位在 PLC 里。
        self.assertIsNone(safety.McsLimits.command_dims(conv.ACS, 6))


class TestAcsPath(unittest.TestCase):
    """ACS 目标不参与笛卡尔限位：本层没有本地正解，不做运动学换算。

    这不是「漏了」，是画在地图上的边界：要让关节角受笛卡尔框约束，就必须
    在本层复刻机型参数，参数一错框就整体偏移。关节限位由 PLC 判。
    """

    def test_acs_is_not_judged(self):
        # 这条姿态在 MCS 里会低于 z 下限，但作为 ACS 目标必须原样放行。
        acs = (90.0, -30.0, 0.0, 0.0, 90.0, 0.0)
        _box(z=(-200.0, 1150.0)).check(conv.ACS, acs)

    def test_acs_target_length_not_checked_here(self):
        # 长度校验在 conventions.position 里做；这里只保证不会因短数组炸。
        _box(z=(-200.0, 1150.0)).check(conv.ACS, (0.0, 0.0))


class TestDescribe(unittest.TestCase):
    def test_enabled(self):
        text = _box(x=(-700.0, 700.0), z=(-200.0, 1150.0)).describe()
        self.assertIn("x[-700.0,700.0]", text)
        self.assertNotIn("rx", text)          # null 的轴不出现

    def test_disabled(self):
        box = safety.McsLimits.from_section({"enabled": False}, source="<test>")
        self.assertIn("未启用", box.describe())


if __name__ == "__main__":
    unittest.main(verbosity=2)
