"""语义层纯逻辑单测：不需要 robonix 运行时、不需要 PLC。

覆盖三件最容易写错的事：
  1. coord_system 的解析（不接受未知值，不做默认兜底）
  2. 变长 position 的长度与有限性校验——ACS 是 dof 个，MCS 是 3 或 6 个，
     长度写错不会报错，只会做另一件事，所以必须在入口拒掉。
  3. 逻辑维数与协议线宽之间的补 0 / 截断。

handler 本身依赖 robonix_api 与 codegen 产物；完整验证见 README「测试」一节。
"""

from __future__ import annotations

import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hdu_cass_plc import conventions as conv  # noqa: E402


def _req(position=None):
    """伪造 gRPC 请求对象：只需要 position 这一个属性。"""
    return types.SimpleNamespace(position=[] if position is None else position)


class TestCoordSystem(unittest.TestCase):
    def test_acs_mcs(self):
        self.assertEqual(conv.parse_coord_system(0), conv.ACS)
        self.assertEqual(conv.parse_coord_system(1), conv.MCS)
        self.assertEqual(conv.parse_coord_system("1"), conv.MCS)

    def test_unknown_rejected(self):
        # 关键：不认识的值必须抛，绝不能默认成 ACS。
        for bad in (2, -1, 9, "acs", "MCS", None):
            with self.assertRaises(ValueError, msg=repr(bad)):
                conv.parse_coord_system(bad)


class TestPositionAcs(unittest.TestCase):
    def test_exact_dof_ok(self):
        vals = conv.position(_req([90.0, -90.0, 0.0]), conv.ACS, dof=3)
        self.assertEqual(vals, (90.0, -90.0, 0.0))

    def test_dof_six_ok(self):
        vals = conv.position(_req([90.0, -90.0, 0.0, 0.0, 90.0, 0.0]), conv.ACS, dof=6)
        self.assertEqual(len(vals), 6)

    def test_short_rejected(self):
        # 关节角没有「只给一半」这回事：少一个就不知道该动几号轴。
        with self.assertRaises(ValueError) as ctx:
            conv.position(_req([90.0, -90.0]), conv.ACS, dof=3)
        self.assertIn("3", str(ctx.exception))

    def test_long_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req([0.0] * 4), conv.ACS, dof=3)

    def test_dof_is_required_by_caller(self):
        # dof 必须由调用方传入：没有「默认 6」这种兜底。
        with self.assertRaises(TypeError):
            conv.position(_req([0.0] * 6), conv.ACS)


class TestPositionMcs(unittest.TestCase):
    def test_three_ok(self):
        self.assertEqual(conv.position(_req([0.0, 635.0, 409.0]), conv.MCS, dof=3),
                         (0.0, 635.0, 409.0))

    def test_six_ok(self):
        vals = conv.position(_req([0.0, 635.0, 409.0, 180.0, 0.0, 90.0]), conv.MCS, dof=3)
        self.assertEqual(len(vals), 6)

    def test_four_or_five_rejected(self):
        for n in (0, 1, 2, 4, 5, 7):
            with self.assertRaises(ValueError, msg="len=%d" % n):
                conv.position(_req([0.0] * n), conv.MCS, dof=3)

    def test_mcs_length_independent_of_dof(self):
        # MCS 恒为 3 或 6，与本体有几个关节无关。
        for dof in (1, 3, 6):
            self.assertEqual(
                len(conv.position(_req([0.0] * 6), conv.MCS, dof=dof)), 6
            )

    def test_nan_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req([0.0, 635.0, float("nan")]), conv.MCS, dof=3)

    def test_inf_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req([float("inf"), 0.0, 0.0]), conv.MCS, dof=3)

    def test_missing_field_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(types.SimpleNamespace(), conv.MCS, dof=3)

    def test_non_numeric_rejected(self):
        with self.assertRaises(ValueError):
            conv.position(_req(["a", 0.0, 0.0]), conv.MCS, dof=3)


class TestWire(unittest.TestCase):
    """逻辑维数 <-> 协议线宽。线上恒 6 维，短了补 0、长了截断。"""

    def test_short_acs_padded(self):
        self.assertEqual(conv.to_wire((1.0, 2.0, 3.0)), (1.0, 2.0, 3.0, 0.0, 0.0, 0.0))

    def test_three_mcs_padded_with_zero_pose(self):
        # MCS 只给 3 个平移：姿态按 0 补齐（不是沿用当前位姿）。
        self.assertEqual(
            conv.to_wire((10.0, 20.0, 30.0)),
            (10.0, 20.0, 30.0, 0.0, 0.0, 0.0),
        )

    def test_six_unchanged(self):
        vals = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        self.assertEqual(conv.to_wire(vals), vals)

    def test_over_wire_rejected(self):
        with self.assertRaises(ValueError):
            conv.to_wire((0.0,) * (conv.WIRE_DIM + 1))

    def test_from_wire_truncates_acs(self):
        wire = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        self.assertEqual(conv.from_wire(wire, 3), (1.0, 2.0, 3.0))

    def test_from_wire_keeps_mcs(self):
        wire = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        self.assertEqual(conv.from_wire(wire, conv.MCS_DIM), wire)


class TestDescribe(unittest.TestCase):
    def test_acs(self):
        text = conv.describe(conv.ACS, (1.0, 2.0, 3.0), dof=3)
        self.assertIn("ACS", text)
        self.assertIn("deg", text)
        self.assertNotIn("4.000", text)

    def test_mcs_full(self):
        text = conv.describe(conv.MCS, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0))
        self.assertIn("MCS", text)
        self.assertIn("mm", text)
        self.assertIn("rx=", text)

    def test_mcs_partial_says_pose_zeroed(self):
        text = conv.describe(conv.MCS, (1.0, 2.0, 3.0))
        self.assertIn("按 0 补齐", text)
        self.assertNotIn("rx=", text)


class TestConstants(unittest.TestCase):
    def test_constants(self):
        # 这三条是用户明确约定的，改动等于改协议。
        self.assertEqual(conv.EULER_ORDER, "xyz")
        self.assertEqual(conv.POSE_FRAME, "base")
        # MCS 维度固定 6；协议线宽也是 6（现有固件的缺陷）。
        self.assertEqual(conv.MCS_DIM, 6)
        self.assertEqual(conv.WIRE_DIM, 6)


if __name__ == "__main__":
    unittest.main()
