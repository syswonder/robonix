"""Parsing the workcell config (workcell.yaml): format, types, fail-closed.

Why a separate file
-------------------
This file holds two things where "getting it wrong is expensive": the PLC's
address, who may drive it, and the motion boundaries. They fail differently,
but all must **blow up at startup** rather than be discovered at runtime:

- wrong address -> hits another machine (another AA55-capable device on the subnet gets driven);
- wrong whitelist -> either nobody can drive it, or anybody can;
- wrong workspace -> out-of-bounds targets are allowed, or legitimate moves are wrongly rejected;
- misspelled key silently ignored -> "I thought it was configured".

So this pins down each one: sections, indentation, key names, types, required
items, duplicates, and whether the shipped template itself can be parsed by
this parser. The criteria (inside/outside the box) are in `tests/test_limits.py`.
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
# comment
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
        # Windows Notepad writes a BOM; the first line must not become an "unknown section".
        got = settings.parse(
            "﻿tcp:\n  host: 1.2.3.4\n  port: 2000\n  allowed_hosts: [1.2.3.4]\n"
        )
        self.assertEqual(got["tcp"]["host"], "1.2.3.4")

    def test_inline_comment_stripped(self):
        got = settings.parse(
            "tcp:\n  host: 10.0.0.1  # real machine\n  port: 2000 # PLC\n"
            "  allowed_hosts: [10.0.0.1]  # only this one\n"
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
    """All errors must carry a line number -- the field edits the file from the error, not the source."""

    def assert_bad(self, text: str, needle: str = "") -> str:
        with self.assertRaises(settings.SettingsError) as ctx:
            settings.parse(text)
        msg = str(ctx.exception)
        if needle:
            self.assertIn(needle, msg)
        return msg

    def test_unknown_section(self):
        self.assert_bad("tcpp:\n  host: 1.2.3.4\n", "unknown section")

    def test_flat_key_hints_its_section(self):
        # The old limits file had this shape (key at top level). The error should directly say "indent under workspace",
        # not just "unknown section x".
        msg = self.assert_bad("x: [-1270, 1270]\n")
        self.assertIn("workspace", msg)
        self.assertIn("line 1", msg)

    def test_section_with_inline_value(self):
        self.assert_bad("tcp: 192.168.0.104\n", "cannot have a value directly")

    def test_top_level_without_colon(self):
        self.assert_bad("tcp\n  host: 1.2.3.4\n")

    def test_indented_before_any_section(self):
        self.assert_bad("  host: 1.2.3.4\n", "indent")

    def test_unknown_key(self):
        # Case where prot is misspelled as port: silently ignoring means "the port quietly falls back to default".
        self.assert_bad("tcp:\n  host: 1.2.3.4\n  prot: 2000\n", "unknown key")

    def test_duplicate_key(self):
        self.assert_bad("tcp:\n  host: 1.2.3.4\n  host: 5.6.7.8\n  port: 2000\n", "duplicate")

    def test_duplicate_section(self):
        self.assert_bad("tcp:\n  host: a\n  port: 1\ntcp:\n  host: b\n  port: 2\n", "duplicate")

    def test_line_without_colon(self):
        self.assert_bad("tcp:\n  host 1.2.3.4\n")

    def test_missing_value(self):
        self.assert_bad("tcp:\n  host:\n  port: 2000\n", "missing value")

    def test_missing_required_port(self):
        self.assert_bad(
            "tcp:\n  host: 1.2.3.4\n  allowed_hosts: [1.2.3.4]\n", "missing port")

    def test_missing_required_host(self):
        self.assert_bad("tcp:\n  port: 2000\n  allowed_hosts: []\n", "missing host")

    def test_missing_required_whitelist(self):
        # Not writing the whitelist != unrestricted: it must be written explicitly by a human ([] or null).
        self.assert_bad("tcp:\n  host: 1.2.3.4\n  port: 2000\n", "missing allowed_hosts")

    def test_missing_tcp_section(self):
        # Limits only, no address: this is not "use the default address", it's an incomplete config.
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
        # Model parameters moved out of this package: forward/inverse kinematics are both handed to the PLC; this layer no longer has kinematics config.
        self.assert_bad(
            "kinematics:\n  dh_a: [1,2,3,4,5,6]\n", "unknown section")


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
        # Spaces almost certainly mean unmatched quotes (or two addresses on one line).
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
    """Whitelist: an exact-match address list, no CIDR, no wildcards."""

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
        # CIDR looks "easier", but this implementation is exact match: writing it must blow up immediately,
        # not turn into "nothing can connect" at runtime.
        with self.assertRaises(settings.SettingsError) as ctx:
            self.parse_hosts("[192.168.0.0/24]")
        self.assertIn("CIDR", str(ctx.exception))

    def test_space_separated_rejected(self):
        # Space separation would be misread as one address containing spaces; commas are required.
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
        self.assertIn("greater than", str(ctx.exception))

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
    """How the target and whitelist from the config file are merged into SDK parameters.

    There is **only one source** for the whitelist (the config file). The one in the
    manifest (if still present) is overridden, with a warning logged at INIT -- this
    test pins "override", so don't switch back to merging someday.
    """

    TCP = settings.TcpTarget("192.168.0.104", 2000, ("192.168.0.104",))

    def test_port_becomes_default(self):
        out = settings.transport_config({"default_port": 9999}, self.TCP)
        self.assertEqual(out["default_port"], 2000)

    def test_whitelist_from_config(self):
        out = settings.transport_config({}, self.TCP)
        self.assertEqual(out["allowed_hosts"], ["192.168.0.104"])

    def test_default_target_auto_added(self):
        # Not setting target_host is the most common path; it must pass its own whitelist.
        tcp = settings.TcpTarget("10.0.0.2", 2000, ("127.0.0.1",))
        out = settings.transport_config({}, tcp)
        self.assertEqual(out["allowed_hosts"], ["127.0.0.1", "10.0.0.2"])

    def test_manifest_value_overridden(self):
        # Old deployment artifacts still have allowed_hosts: the config file wins; don't let whichever side is bigger win.
        out = settings.transport_config(
            {"allowed_hosts": ["127.0.0.1"]}, self.TCP)
        self.assertEqual(out["allowed_hosts"], ["192.168.0.104"])

    def test_explicit_unrestricted_stays_empty(self):
        # Empty = explicitly unrestricted. Stuffing the default target in would secretly turn it into "only this one allowed".
        tcp = settings.TcpTarget("10.0.0.2", 2000, ())
        out = settings.transport_config({}, tcp)
        self.assertEqual(out["allowed_hosts"], [])

    def test_input_not_mutated(self):
        cfg = {"allowed_hosts": ["127.0.0.1"]}
        settings.transport_config(cfg, self.TCP)
        self.assertEqual(cfg["allowed_hosts"], ["127.0.0.1"])


class TestConfigCandidates(unittest.TestCase):
    """Resolution order for workcell_file: deployment repo root takes priority over package root.

    The deployment root is not read from ``RBNX_INVOCATION_CWD`` (in practice rbnx
    gives the package directory), but found by walking upward from the package root
    for ``robonix_manifest*.yaml``. See test_find_deploy_root_*.
    """

    def setUp(self):
        # Use a temp dir as package root, to avoid finding a real deployment root upward in the real repo and making assertions drift with cwd.
        self.tmp = tempfile.TemporaryDirectory()
        self.pkg = os.path.join(self.tmp.name, "packages", "primitives", "prim")
        os.makedirs(self.pkg)
        self._old_cwd = os.environ.pop("RBNX_INVOCATION_CWD", None)

    def tearDown(self):
        # Tests may set it (test_invocation_cwd_is_a_fallback); clear it first, then restore.
        os.environ.pop("RBNX_INVOCATION_CWD", None)
        if self._old_cwd is not None:
            os.environ["RBNX_INVOCATION_CWD"] = self._old_cwd
        self.tmp.cleanup()

    def test_absolute_used_alone(self):
        self.assertEqual(
            settings.config_candidates("/abs/workcell.yaml", self.pkg), ["/abs/workcell.yaml"]
        )

    def test_deploy_root_first(self):
        # packages/primitives/prim -> deployment root is the tmp top level (place a manifest as marker).
        with open(os.path.join(self.tmp.name, "robonix_manifest.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")
        cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        self.assertEqual(
            os.path.abspath(cands[0]),
            os.path.join(os.path.abspath(self.tmp.name), "config", "workcell.yaml"),
        )

    def test_layout_no_longer_matters(self):
        """Regression for this field failure: RBNX_INVOCATION_CWD is the package directory, cwd is the package directory too.

        The old implementation would arrive at a single candidate "<pkg>/config/workcell.yaml", and then INIT
        failed. Now the deployment root is found, independent of cwd / that variable.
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
        """When the old rbnx set RBNX_INVOCATION_CWD to the deployment root, that candidate is still valid.

        The current version gives the package directory (so it's just a duplicate of the package root candidate), but don't assume here --
        give both once, ordered after the upward-found deployment root.
        """
        os.environ["RBNX_INVOCATION_CWD"] = "/deploy"
        cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        self.assertIn("/deploy/config/workcell.yaml", cands)

    def test_package_root_is_last_resort(self):
        cands = settings.config_candidates("config/workcell.yaml", self.pkg)
        self.assertEqual(cands[-1], os.path.join(self.pkg, "config", "workcell.yaml"))


class TestFindDeployRoot(unittest.TestCase):
    """Deployment root is identified by manifest file, not fixed depth -- url: packages get cloned under cache/."""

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
        # url: packages live under rbnx-boot/cache/<sha>/<name>; nesting differs but marker is the same.
        pkg = os.path.join(self.root, "rbnx-boot", "cache", "abc123", "prim")
        os.makedirs(pkg)
        self.assertEqual(settings.find_deploy_root(pkg), os.path.abspath(self.root))

    def test_none_without_marker(self):
        # A standalone tree (the one above has its own manifest and would correctly be found).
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
        # Docs say robonix_manifest*.yaml, not just two fixed filenames.
        os.remove(os.path.join(self.root, "robonix_manifest.yaml"))
        with open(os.path.join(self.root, "robonix_manifest.dev.yaml"), "w") as fh:
            fh.write("manifestVersion: 1\n")
        pkg = os.path.join(self.root, "pkg")
        os.makedirs(pkg)
        self.assertEqual(settings.find_deploy_root(pkg), os.path.abspath(self.root))


class TestShippedTemplate(unittest.TestCase):
    """The in-package template must be parsable by this parser -- otherwise copying it in the field fails INIT."""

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
        # The template whitelist cannot be empty (that means anybody can drive), and must include the default target,
        # otherwise the "don't set target_host" path rejects itself.
        tcp = settings.tcp_target(self.data, source=self.PATH)
        self.assertTrue(tcp.allowed_hosts, "template whitelist cannot be empty")
        self.assertIn(tcp.host, tcp.allowed_hosts)

    def test_all_axes_present(self):
        block = self.data["workspace"]
        for name in settings.AXES:
            self.assertIn(name, block, "template is missing the %s line" % name)

    def test_limits_box_is_usable(self):
        box = safety.McsLimits.from_section(
            self.data["workspace"], source="<ship>"
        )
        self.assertTrue(box.active)
        # A typical MCS pose is inside the box (the box only checks MCS, see safety.py).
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
