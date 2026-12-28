"""Client and ASR instructions must resolve in full on the selected map."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
from intent import control, parse

sys.path.pop(0)


class Commands(unittest.TestCase):
    saved = ("A", "B", "C", "入口", "大厅", "电梯", "房间", "目标点一", "房间门口", "起点")

    def check(self, prompts, expected, *, through=False, preview=False):
        for text in prompts:
            with self.subTest(prompt=text):
                intent = parse(text, self.saved)
                self.assertEqual(intent.kind, "route")
                self.assertEqual(intent.names, expected)
                self.assertEqual(intent.through, through)
                self.assertEqual(intent.preview, preview)

    def test_single_destination(self):
        self.check(["去房间", "请直接导航至房间。", "帮我前往房间，停一下"], ("房间",))
        self.check(["去目标点一", "去目标点 1", "去目标点１。"], ("目标点一",))
        self.check(["机器狗，去房间门口"], ("房间门口",))
        self.check(["请带我回到地图起点"], ("起点",))
        self.check(["去A点", "go to a", "去Ａ"], ("A",))

    def test_station_order_with_and_without_punctuation(self):
        self.check(
            [
                "依次去大厅、电梯和房间。",
                "请依次到达大厅电梯房间",
                "一次去大厅电梯和房间",
                "请你先到大厅，然后去电梯，最后去房间",
                "依次去三个地点：大厅、电梯、房间",
                "按顺序去3个地方大厅电梯房间",
            ],
            ("大厅", "电梯", "房间"),
        )
        self.check(["去 A，再到 B，最后回 A", "按顺序去A点B点A点"], ("A", "B", "A"))

    def test_through_order_including_destination_first(self):
        self.check(
            [
                "经过电梯和入口，最后回到起点",
                "经过电梯和入口最后回到起点",
                "先途经电梯、入口，再到起点",
                "连续途经电梯和入口，终点是起点",
                "回到起点，途中经过电梯和入口",
                "去电梯、入口和起点，中途不停靠",
                "依次去电梯、入口和起点，中间不要停",
                "连续经过电梯和入口再返回起点",
            ],
            ("电梯", "入口", "起点"),
            through=True,
        )
        self.check(["途经A点和B点最后到C点", "去C，途经A和B"], ("A", "B", "C"), through=True)

    def test_preview_variants(self):
        self.check(
            ["只预览路线：去大厅", "预览请直接去大厅", "去大厅的路线", "去大厅？"],
            ("大厅",),
            preview=True,
        )
        self.check(["规划一下经过A再到B"], ("A", "B"), through=True, preview=True)

    def test_not_a_partial_command(self):
        for text in [
            "", "入口", "不要去入口", "依次去入口、未知地点、房间", "去A再去",
            "经过B", "去入口然后取消导航", "依次去三个地点入口房间", "A和B",
        ]:
            with self.subTest(prompt=text), self.assertRaises(ValueError):
                parse(text, self.saved)

    def test_readable_alias_collision_is_not_guessed(self):
        with self.assertRaisesRegex(ValueError, "重名"):
            parse("去一号", ["一号", "1号"])
        with self.assertRaisesRegex(ValueError, "重名"):
            parse("去会议室A", ["会议室 A", "会议室a"])

    def test_queries_do_not_depend_on_the_waypoint_file(self):
        for kind, texts in {
            "stop": ["停", "停一下", "取消导航", "立即停止当前任务", "取消导航任务", "stop"],
            "status": ["现在到哪了", "导航状态"],
            "list": ["有哪些地点", "查看已保存的目标点", "列出地标"],
            "help": ["帮助", "怎么导航"],
        }.items():
            for text in texts:
                with self.subTest(prompt=text):
                    self.assertEqual(control(text).kind, kind)
        self.assertIsNone(control("去A，停一下"))
