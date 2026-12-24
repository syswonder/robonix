"""Native HOME regression tests: mocks only, no PLC connection."""
import ast
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hdu_cass_plc import link, plc
from hdu_cass_plc.plc_sdk import client, protocol


class TestNativeHome(unittest.TestCase):
    def test_sdk_sends_home_without_payload(self):
        cli = client.RobonixClient.__new__(client.RobonixClient)
        cli.request = Mock()
        cli.home(timeout=123.0)
        cli.request.assert_called_once_with(protocol.CMD_HOME, timeout=123.0)
        self.assertEqual(protocol.CMD_HOME, 0x03)

    def test_link_uses_session_home_and_invalidates_position(self):
        arm = link.CassPlc(default_port=2000, home_timeout_s=123.0)
        arm._last_pos[("plc", 2000)] = (1, 2, 3)
        cli = Mock()
        def run(host, port, action):
            self.assertEqual((host, port), ("plc", 2000))
            return action(cli)
        arm._run = Mock(side_effect=run)
        result = arm.home("plc", 0)
        cli.home.assert_called_once_with(timeout=123.0)
        cli.move.assert_not_called()
        self.assertNotIn(("plc", 2000), arm._last_pos)
        self.assertIs(result, cli.home.return_value)

    def test_bridge_preserves_failure(self):
        transport = Mock()
        transport.home.return_value = link.Reply.failure(3, "timeout")
        result = plc.PlcBridge(transport).home("plc", 2000)
        transport.home.assert_called_once_with("plc", 2000)
        self.assertFalse(result.transport_ok)
        self.assertEqual((result.transport_error, result.plc_status), (3, -1))

    def test_home_timeout_validation(self):
        self.assertEqual(link.transport_config({})["home_timeout_s"], 120.0)
        for value in (0, -1, float("nan"), 2):
            with self.subTest(value=value), self.assertRaises(ValueError):
                link.transport_config({"home_timeout_s": value})

    def test_deploy_only_keys_are_ignored(self):
        cfg = link.transport_config(
            {"allowed_hosts": ["plc"], "default_port": 2000, "io_timeout_s": 4.0}
        )
        self.assertEqual(cfg["io_timeout_s"], 4.0)
        self.assertNotIn("allowed_hosts", cfg)
        self.assertNotIn("default_port", cfg)
        arm = link.CassPlc.from_mapping(cfg, default_port=2000, allowed_hosts=["plc"])
        self.assertEqual(arm.default_port, 2000)

    def test_handler_calls_home_and_records_only_success(self):
        # Load the real handler function body without registering any runtime services.
        source = Path(__file__).resolve().parents[1] / "hdu_cass_plc/main.py"
        tree = ast.parse(source.read_text())
        fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_home_fields")
        bridge = Mock()
        record = Mock()
        note = Mock()
        note_status = Mock()
        namespace = dict(_guard=lambda: True, _target=lambda req: ("plc", 2000),
                         _bridge=bridge, _record=record, _note_link=note,
                         _note_plc_status=note_status,
                         time=SimpleNamespace(monotonic=lambda: 1.0), log=Mock(), TE_NOT_READY=11)
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(source), "exec"), namespace)
        for ok, status, error in ((True, 0, 0), (True, 4, 0), (False, -1, 3)):
            record.reset_mock()
            note_status.reset_mock()
            bridge.reset_mock()
            bridge.home.return_value = SimpleNamespace(transport_ok=ok, plc_status=status,
                                                       transport_error=error, plc_err=8, plc_busy=0)
            result = namespace["_home_fields"](object())
            bridge.home.assert_called_once_with("plc", 2000)
            bridge.move.assert_not_called()
            note_status.assert_called_once_with(status)
            self.assertEqual(result["plc_status"], status)
            self.assertEqual(result["transport_error"], error)
            if ok and status == 0:
                record.assert_called_once_with(homed=True)
            else:
                record.assert_not_called()
        namespace["_guard"] = lambda: False
        bridge.reset_mock()
        self.assertEqual(namespace["_home_fields"](object())["transport_error"], 11)
        bridge.home.assert_not_called()
