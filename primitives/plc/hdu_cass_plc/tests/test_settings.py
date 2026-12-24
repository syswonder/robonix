"""工位配置（workcell.yaml）的解析：格式、类型、fail-closed。

为什么单独一个文件
------------------
这份文件里装着两件「错了很贵」的东西：PLC 的地址、谁可以驱动它，以及运动
边界。它们的错法不同，但都必须是**启动就炸**而不是运行期才发现：

- 地址读错 → 打到另一台机器上（网段里另一台认 AA55 的设备会被驱动）；
- 白名单读错 → 要么谁都驱动不了，要么谁都能驱动；
- 工作空间读错 → 越界目标被放行，或者合法动作被误杀；
- 键名拼错被静默忽略 → 「我以为配上了」。

所以这里逐条钉住：小节、缩进、键名、类型、必填项、重复定义，以及交付的
模板本身能不能被自己解析。判据（框内/框外）在 `tests/test_limits.py`。
"""

from __future__ import annotations

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from hdu_cass_plc import conventions as conv  # noqa: E402
from hdu_cass_plc import safety, settings  # noqa: E402

GOOD = """\
# 注释
tcp:
  host: 192.168.0.104
  port: 2000
  allowed_hosts: [192.168.0.104, 127.0.0.1]

workspace:
  enabled: true
  x: [-700.0, 700.0]
  y: [-700, 700]
  z: [-200.0, 900.0]
  rx: null
  ry: null
  rz: null

"""


class TestShape(unittest.TestCase):
    def test_typical_file(self):
        got = settings.parse(GOOD)
        self.assertEqual(
            got["tcp"],
            {
                "host": "192.168.0.104",
                "port": 2000,
                "allowed_hosts": ("192.168.0.104", "127.0.0.1"),
            },
        )
        self.assertTrue(got["workspace"]["enabled"])
        self.assertEqual(got["workspace"]["x"], (-700.0, 700.0))
        self.assertEqual(got["workspace"]["z"], (-200.0, 900.0))
        self.assertIsNone(got["workspace"]["rx"])

    def test_bom_tolerated(self):
        # Windows 记事本会写 BOM，不能让第一行变成「不认识的小节」。
        got = settings.parse(
            "﻿tcp:\n  host: 1.2.3.4\n  port: 2000\n  allowed_hosts: [1.2.3.4]\n"
        )
        self.assertEqual(got["tcp"]["host"], "1.2.3.4")

    def test_inline_comment_stripped(self):
        got = settings.parse(
            "tcp:\n  host: 10.0.0.1  # 真机\n  port: 2000 # PLC\n"
            "  allowed_hosts: [10.0.0.1]  # 只放这一台\n"
        )
        self.assertEqual(
            got["tcp"],
            {"host": "10.0.0.1", "port": 2000, "allowed_hosts": ("10.0.0.1",)},
        )

    def test_blank_lines_ignored(self):
        got = settings.parse(
            "\n\ntcp:\n\n  host: 10.0.0.1\n\n  port: 2000\n"
            "  allowed_hosts: [10.0.0.1]\n\n"
        )
        self.assertEqual(got["tcp"]["port"], 2000)

    def test_tab_indentation_accepted(self):
        got = settings.parse(
            "tcp:\n\thost: 10.0.0.1\n\tport: 2000\n\tallowed_hosts: [10.0.0.1]\n"
        )
        self.assertEqual(got["tcp"]["host"], "10.0.0.1")

    def test_disabled_workspace_default_enabled_true(self):
        got = settings.parse("workspace:\n  z: [-200, 900]\n")
        self.assertTrue(got["workspace"]["enabled"])


class TestRejections(unittest.TestCase):
    """所有错误都要带行号 —— 现场是照着报错改文件，不是看源码。"""

    def assert_bad(self, text: str, needle: str = "") -> str:
        with self.assertRaises(settings.SettingsError) as ctx:
            settings.parse(text)
        msg = str(ctx.exception)
        if needle:
            self.assertIn(needle, msg)
        return msg

    def test_unknown_section(self):
        self.assert_bad("tcpp:\n  host: 1.2.3.4\n", "不认识的小节")

    def test_flat_key_hints_its_section(self):
        # 旧版限位文件就是这个形状（键顶格）。报错要直接说「缩进到 workspace 下面」，
        # 而不是只说「不认识的小节 x」。
        msg = self.assert_bad("x: [-1270, 1270]\n")
        self.assertIn("workspace", msg)
        self.assertIn("第 1 行", msg)

    def test_section_with_inline_value(self):
        self.assert_bad("tcp: 192.168.0.104\n", "不能直接跟值")

    def test_top_level_without_colon(self):
        self.assert_bad("tcp\n  host: 1.2.3.4\n")

    def test_indented_before_any_section(self):
        self.assert_bad("  host: 1.2.3.4\n", "缩进")

    def test_unknown_key(self):
        # prot 拼错成 port 的情况：静默忽略等于「端口悄悄回到默认」。
        self.assert_bad("tcp:\n  host: 1.2.3.4\n  prot: 2000\n", "不认识的键")

    def test_duplicate_key(self):
        self.assert_bad("tcp:\n  host: 1.2.3.4\n  host: 5.6.7.8\n  port: 2000\n", "重复")

    def test_duplicate_section(self):
        self.assert_bad("tcp:\n  host: a\n  port: 1\ntcp:\n  host: b\n  port: 2\n", "重复")

    def test_line_without_colon(self):
        self.assert_bad("tcp:\n  host 1.2.3.4\n")

    def test_missing_value(self):
        self.assert_bad("tcp:\n  host:\n  port: 2000\n", "缺值")

    def test_missing_required_port(self):
        self.assert_bad(
            "tcp:\n  host: 1.2.3.4\n  allowed_hosts: [1.2.3.4]\n", "缺 port")

    def test_missing_required_host(self):
        self.assert_bad("tcp:\n  port: 2000\n  allowed_hosts: []\n", "缺 host")

    def test_missing_required_whitelist(self):
        # 不写白名单 ≠ 不限制：必须由人显式写出来（[] 或 null）。
        self.assert_bad("tcp:\n  host: 1.2.3.4\n  port: 2000\n", "缺 allowed_hosts")

    def test_missing_tcp_section(self):
        # 只有限位、没有地址：这不是「用默认地址」，是配置没写完。
        with self.assertRaises(settings.SettingsError) as ctx:
            settings.tcp_target(settings.parse("workspace:\n  z: [-200, 900]\n"))
        self.assertIn("tcp", str(ctx.exception))

    def test_missing_file_is_error(self):
        with self.assertRaises(settings.SettingsError):
            settings.load("/nonexistent/workcell.yaml")

    def test_section_helper_rejects_absent(self):
        with self.assertRaises(settings.SettingsError):
            settings.section(settings.parse(GOOD), "nope")

    def test_kinematics_section_no_longer_recognized(self):
        # 机型参数已移出本包：正解/逆解都交给 PLC，本层不再有运动学配置。
        self.assert_bad(
            "kinematics:\n  dh_a: [1,2,3,4,5,6]\n", "不认识的小节")


class TestRemovedHomeConfig(unittest.TestCase):
    def test_legacy_home_rejected(self):
        with self.assertRaises(settings.SettingsError):
            settings.parse("home:\n  position: [0, 0, 0]\n")


class TestHostValue(unittest.TestCase):
    def parse_host(self, raw: str) -> str:
        return settings.parse(
            "tcp:\n  host: %s\n  port: 2000\n  allowed_hosts: [1.2.3.4]\n" % raw
        )["tcp"]["host"]

    def test_bare(self):
        self.assertEqual(self.parse_host("192.168.0.104"), "192.168.0.104")

    def test_double_quoted(self):
        self.assertEqual(self.parse_host('"192.168.0.104"'), "192.168.0.104")

    def test_single_quoted(self):
        self.assertEqual(self.parse_host("'plc.local'"), "plc.local")

    def test_hostname(self):
        self.assertEqual(self.parse_host("plc-1.local"), "plc-1.local")

    def test_empty_rejected(self):
        with self.assertRaises(settings.SettingsError):
            self.parse_host('""')

    def test_inner_space_rejected(self):
        # 带空格几乎一定是引号没配对（或者把两个地址写在一行）。
        with self.assertRaises(settings.SettingsError):
            self.parse_host('"192.168.0.104 192.168.0.105"')


class TestPortValue(unittest.TestCase):
    def parse_port(self, raw: str) -> int:
        return settings.parse(
            "tcp:\n  host: 1.2.3.4\n  port: %s\n  allowed_hosts: [1.2.3.4]\n" % raw
        )["tcp"]["port"]

    def test_typical(self):
        self.assertEqual(self.parse_port("2000"), 2000)

    def test_bounds(self):
        self.assertEqual(self.parse_port("1"), 1)
        self.assertEqual(self.parse_port("65535"), 65535)

    def test_out_of_range_rejected(self):
        for raw in ("0", "-1", "65536", "70000"):
            with self.assertRaises(settings.SettingsError, msg=raw):
                self.parse_port(raw)

    def test_non_integer_rejected(self):
        for raw in ("abc", "20.5", '"2000x"'):
            with self.assertRaises(settings.SettingsError, msg=raw):
                self.parse_port(raw)


class TestAllowedHosts(unittest.TestCase):
    """白名单：精确匹配的地址列表，没有网段、没有通配。"""

    def parse_hosts(self, raw: str):
        return settings.parse(
            "tcp:\n  host: 1.2.3.4\n  port: 2000\n  allowed_hosts: %s\n" % raw
        )["tcp"]["allowed_hosts"]

    def test_list(self):
        self.assertEqual(
            self.parse_hosts("[192.168.0.104, 10.0.0.2]"),
            ("192.168.0.104", "10.0.0.2"),
        )

    def test_single_without_brackets(self):
        self.assertEqual(self.parse_hosts("192.168.0.104"), ("192.168.0.104",))

    def test_quoted_entries(self):
        self.assertEqual(
            self.parse_hosts('["10.0.0.2", \'plc.local\']'),
            ("10.0.0.2", "plc.local"),
        )

    def test_duplicates_deduped(self):
        self.assertEqual(
            self.parse_hosts("[10.0.0.2, 10.0.0.2]"), ("10.0.0.2",)
        )

    def test_empty_list_means_unrestricted(self):
        for raw in ("[]", "[ ]"):
            self.assertEqual(self.parse_hosts(raw), (), raw)

    def test_null_means_unrestricted(self):
        for raw in ("null", "None", "~", "-"):
            self.assertEqual(self.parse_hosts(raw), (), raw)

    def test_cidr_rejected(self):
        # 网段看起来「更省事」，但这个实现是精确匹配：写进来必须当场炸，
        # 而不是运行期变成「整段都连不上」。
        with self.assertRaises(settings.SettingsError) as ctx:
            self.parse_hosts("[192.168.0.0/24]")
        self.assertIn("网段", str(ctx.exception))

    def test_space_separated_rejected(self):
        # 空格分隔会被误读成一个带空格的地址；要求逗号。
        with self.assertRaises(settings.SettingsError):
            self.parse_hosts("[10.0.0.2 10.0.0.3]")

    def test_null_inside_list_rejected(self):
        with self.assertRaises(settings.SettingsError):
            self.parse_hosts("[null]")

    def test_tcp_target_carries_hosts(self):
        tcp = settings.tcp_target(settings.parse(GOOD))
        self.assertEqual(tcp.allowed_hosts, ("192.168.0.104", "127.0.0.1"))
        self.assertEqual(tcp.endpoint, "192.168.0.104:2000")


class TestLimitsValues(unittest.TestCase):
    def parse_axis(self, raw: str):
        return settings.parse("workspace:\n  x: %s\n" % raw)["workspace"]["x"]

    def test_range(self):
        self.assertEqual(self.parse_axis("[-700, 700]"), (-700.0, 700.0))

    def test_floats(self):
        self.assertEqual(self.parse_axis("[-1270.5, 0.25]"), (-1270.5, 0.25))

    def test_null_forms(self):
        for raw in ("null", "None", "~", "-"):
            self.assertIsNone(self.parse_axis(raw), raw)

    def test_missing_brackets_rejected(self):
        with self.assertRaises(settings.SettingsError):
            self.parse_axis("-700 700")

    def test_wrong_arity_rejected(self):
        with self.assertRaises(settings.SettingsError):
            self.parse_axis("[-700, 0, 700]")

    def test_reversed_rejected(self):
        with self.assertRaises(settings.SettingsError) as ctx:
            self.parse_axis("[700, -700]")
        self.assertIn("大于", str(ctx.exception))

    def test_non_numeric_rejected(self):
        with self.assertRaises(settings.SettingsError):
            self.parse_axis("[a, b]")

    def test_infinite_rejected(self):
        with self.assertRaises(settings.SettingsError):
            self.parse_axis("[-inf, inf]")

    def test_unknown_axis_rejected(self):
        with self.assertRaises(settings.SettingsError):
            settings.parse("workspace:\n  zmin: -200\n")

    def test_enabled_must_be_bool(self):
        with self.assertRaises(settings.SettingsError):
            settings.parse("workspace:\n  enabled: [1, 2]\n")


class TestTransportConfig(unittest.TestCase):
    """配置文件里的目标与白名单怎么并进 SDK 参数。

    白名单**只有一个来源**（配置文件）。清单里那份（如果还留着）会被覆盖，
    INIT 时打一条 warning —— 这条测试钉住「覆盖」这件事，别哪天又变回合并。
    """

    TCP = settings.TcpTarget("192.168.0.104", 2000, ("192.168.0.104",))

    def test_port_becomes_default(self):
        out = settings.transport_config({"default_port": 9999}, self.TCP)
        self.assertEqual(out["default_port"], 2000)

    def test_whitelist_from_config(self):
        out = settings.transport_config({}, self.TCP)
        self.assertEqual(out["allowed_hosts"], ["192.168.0.104"])

    def test_default_target_auto_added(self):
        # 不填 target_host 是最常用的路径；它必须过得了自己的白名单。
        tcp = settings.TcpTarget("10.0.0.2", 2000, ("127.0.0.1",))
        out = settings.transport_config({}, tcp)
        self.assertEqual(out["allowed_hosts"], ["127.0.0.1", "10.0.0.2"])

    def test_manifest_value_overridden(self):
        # 老部署件里还留着 allowed_hosts：以配置文件为准，不能两边谁大听谁的。
        out = settings.transport_config(
            {"allowed_hosts": ["127.0.0.1"]}, self.TCP)
        self.assertEqual(out["allowed_hosts"], ["192.168.0.104"])

    def test_explicit_unrestricted_stays_empty(self):
        # 空 = 显式不限制。往里塞默认目标会把它悄悄改成「只允许它」。
        tcp = settings.TcpTarget("10.0.0.2", 2000, ())
        out = settings.transport_config({}, tcp)
        self.assertEqual(out["allowed_hosts"], [])

    def test_input_not_mutated(self):
        cfg = {"allowed_hosts": ["127.0.0.1"]}
        settings.transport_config(cfg, self.TCP)
        self.assertEqual(cfg["allowed_hosts"], ["127.0.0.1"])


class TestConfigCandidates(unittest.TestCase):
    """workcell_file 的解析顺序：部署仓库根优先于包根。

    部署根不是从 ``RBNX_INVOCATION_CWD`` 读的（实测 rbnx 给的是包目录），
    而是从包根向上找 ``robonix_manifest*.yaml``。见 test_find_deploy_root_*。
    """

    def setUp(self):
        # 包根用临时目录，避免在真实仓库里向上找到部署根、让断言随 cwd 漂移。
        self.tmp = tempfile.TemporaryDirectory()
        self.pkg = os.path.join(self.tmp.name, "packages", "primitives", "prim")
        os.makedirs(self.pkg)
        self._old_cwd = os.environ.pop("RBNX_INVOCATION_CWD", None)

    def tearDown(self):
        # 测试里可能设过它（test_invocation_cwd_is_a_fallback），先清干净再还原。
        os.environ.pop("RBNX_INVOCATION_CWD", None)
        if self._old_cwd is not None:
            os.environ["RBNX_INVOCATION_CWD"] = self._old_cwd
        self.tmp.cleanup()

    def test_absolute_used_alone(self):
        self.assertEqual(
            settings.config_candidates("/abs/workcell.yaml", self.pkg), ["/abs/workcell.yaml"]
        )

    def test_deploy_root_first(self):
        # packages/primitives/prim → 部署根在 tmp 顶层（放一个清单当标志）。
        with open(os.path.join(self.tmp.name, "robonix_manifest.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")
        cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        self.assertEqual(
            os.path.abspath(cands[0]),
            os.path.join(os.path.abspath(self.tmp.name), "config", "workcell.yaml"),
        )

    def test_layout_no_longer_matters(self):
        """现场这次故障的回归：RBNX_INVOCATION_CWD 是包目录，cwd 也是包目录。

        旧实现会得出「只剩 <包>/config/workcell.yaml」这一个候选，然后 INIT
        失败。现在部署根能被找到，路径与 cwd / 该变量都无关。
        """
        with open(os.path.join(self.tmp.name, "robonix_manifest.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")
        os.environ["RBNX_INVOCATION_CWD"] = self.pkg
        old = os.getcwd()
        os.chdir(self.pkg)
        try:
            cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        finally:
            os.chdir(old)
        self.assertIn(
            os.path.join(os.path.abspath(self.tmp.name), "config", "workcell.yaml"),
            [os.path.abspath(p) for p in cands],
        )

    def test_invocation_cwd_is_a_fallback(self):
        """旧版 rbnx 把 RBNX_INVOCATION_CWD 设成部署根时，那条候选仍然有效。

        当前版本给的是包目录（所以只是重复包根候选），但这里不假设——
        两种都给一次，排在向上找到的部署根之后。
        """
        os.environ["RBNX_INVOCATION_CWD"] = "/deploy"
        cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        self.assertIn("/deploy/config/workcell.yaml", cands)

    def test_package_root_is_last_resort(self):
        cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        self.assertEqual(cands[-1], os.path.join(self.pkg, "config/workcell.yaml"))


class TestFindDeployRoot(unittest.TestCase):
    """部署根靠清单文件识别，不靠固定层级 —— url: 包会被克隆到 cache/ 下。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = self.tmp.name
        with open(os.path.join(self.root, "robonix_manifest.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")

    def tearDown(self):
        self.tmp.cleanup()

    def test_found_from_nested_package(self):
        pkg = os.path.join(self.root, "packages", "primitives", "prim")
        os.makedirs(pkg)
        self.assertEqual(settings.find_deploy_root(pkg), os.path.abspath(self.root))

    def test_found_from_boot_cache_layout(self):
        # url: 型包在 rbnx-boot/cache/<sha>/<name> 下，层数不同但标志相同。
        pkg = os.path.join(self.root, "rbnx-boot", "cache", "abc123", "prim")
        os.makedirs(pkg)
        self.assertEqual(settings.find_deploy_root(pkg), os.path.abspath(self.root))

    def test_none_without_marker(self):
        # 单独一棵树（上面那棵自己就带清单，会正确地被找到）。
        with tempfile.TemporaryDirectory() as bare:
            lonely = os.path.join(bare, "no-manifest-here")
            os.makedirs(lonely)
            self.assertIsNone(settings.find_deploy_root(lonely))

    def test_local_manifest_also_counts(self):
        os.remove(os.path.join(self.root, "robonix_manifest.yaml"))
        with open(os.path.join(self.root, "robonix_manifest.local.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")
        pkg = os.path.join(self.root, "pkg")
        os.makedirs(pkg)
        self.assertEqual(settings.find_deploy_root(pkg), os.path.abspath(self.root))

    def test_any_manifest_glob_counts(self):
        # 文档写的是 robonix_manifest*.yaml，不只是两个固定文件名。
        os.remove(os.path.join(self.root, "robonix_manifest.yaml"))
        with open(os.path.join(self.root, "robonix_manifest.dev.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")
        pkg = os.path.join(self.root, "pkg")
        os.makedirs(pkg)
        self.assertEqual(settings.find_deploy_root(pkg), os.path.abspath(self.root))


class TestShippedTemplate(unittest.TestCase):
    """包内模板必须能被自己解析 —— 否则现场复制过去就 INIT 失败。"""

    def setUp(self):
        here = os.path.dirname(os.path.abspath(__file__))
        self.PATH = os.path.join(here, "..", "config", "workcell.example.yaml")
        self.assertTrue(os.path.isfile(self.PATH), self.PATH)
        self.data = settings.load(self.PATH)

    def test_tcp_target(self):
        tcp = settings.tcp_target(self.data, source=self.PATH)
        self.assertTrue(tcp.host)
        self.assertTrue(0 < tcp.port < 65536)
        self.assertEqual(tcp.endpoint, "%s:%d" % (tcp.host, tcp.port))

    def test_whitelist_covers_default_target(self):
        # 模板里白名单不能是空的（那等于谁都能驱动），而且必须包含默认目标，
        # 否则「不填 target_host」这条路径自己就被拒了。
        tcp = settings.tcp_target(self.data, source=self.PATH)
        self.assertTrue(tcp.allowed_hosts, "模板的白名单不能为空")
        self.assertIn(tcp.host, tcp.allowed_hosts)

    def test_all_axes_present(self):
        block = self.data["workspace"]
        for name in settings.AXES:
            self.assertIn(name, block, "模板里缺 %s 这一行" % name)

    def test_limits_box_is_usable(self):
        box = safety.McsLimits.from_section(
            self.data["workspace"], source="<ship>"
        )
        self.assertTrue(box.active)
        # 一个典型的 MCS 位姿在框内（框只判 MCS，见 safety.py）。
        box.check(conv.MCS, (90.0, 75.0, -46.0, 0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main(verbosity=2)


class TestBoolValue(unittest.TestCase):
    """Semantic booleans must reject typos instead of silently becoming False."""

    def test_accepts_bool_and_tokens(self):
        for raw in (True, "true", "TRUE", "yes", "on", "1", 1):
            self.assertTrue(settings.bool_value(raw, "k"))
        for raw in (False, "false", "no", "off", "0", 0):
            self.assertFalse(settings.bool_value(raw, "k"))

    def test_rejects_typos(self):
        for raw in ("ture", "flase", "", None, 2, -1, 1.5, []):
            with self.assertRaises(ValueError, msg=repr(raw)):
                settings.bool_value(raw, "k")
