# SPDX-License-Identifier: Apache-2.0
# -*- coding: utf-8 -*-
"""Unit tests for the controller RS485 transport against a FakeRC stub.

The controller's signal table misplaces values when it holds 2+ entries, so
the read path must keep exactly one entry ("_rd"), force a poll via
update_tio_rs_signal, delete the entry after every attempt, and be suppressed
while the arm is moving.
"""
import unittest
from unittest.mock import patch

from jaka_arm.rs485 import Rs485Transport, handle_request


class FakeRC:
    def __init__(self, values=None, drop_adds=False):
        self.values = dict(values or {})
        self.drop_adds = drop_adds
        self.table = {}
        self.adds = []
        self.deleted = []
        self.updates = []
        self.max_table_len = 0
        self.sent = []
        self.send_code = 0
        self.configured = []

    def set_tio_pin_mode(self, *args):
        self.configured.append(("pin", args))
        return (0,)

    def set_rs485_chn_mode(self, *args):
        self.configured.append(("mode", args))
        return (0,)

    def set_rs485_chn_comm(self, *args):
        self.configured.append(("comm", args))
        return (0,)

    def send_tio_rs_command(self, chn, payload):
        self.sent.append((chn, bytes(payload)))
        return (self.send_code,)

    def add_tio_rs_signal(self, sig):
        name = sig["sig_name"]
        if self.table and name not in self.table:
            raise AssertionError("signal table must never hold 2 entries")
        self.adds.append(name)
        if not self.drop_adds:
            self.table[name] = {"sig_name": name,
                                "value": self.values.get(sig["sig_addr"])}
        self.max_table_len = max(self.max_table_len, len(self.table))
        return (0,)

    def update_tio_rs_signal(self, sig):
        self.updates.append(dict(sig))
        return (0,)

    def del_tio_rs_signal(self, name):
        self.table.pop(name, None)
        self.deleted.append(name)
        return (0,)

    def get_rs485_signal_info(self):
        return (0, list(self.table.values()))


class TestRs485Transport(unittest.TestCase):
    def setUp(self):
        import jaka_arm.rs485 as mod
        self._mod = mod
        self._add = mod.READ_WAIT_ADD
        self._update = mod.READ_WAIT_UPDATE
        mod.READ_WAIT_ADD = 0
        mod.READ_WAIT_UPDATE = 0
        patch("jaka_arm.rs485.time.sleep").start()
        self.addCleanup(patch.stopall)

    def tearDown(self):
        self._mod.READ_WAIT_ADD = self._add
        self._mod.READ_WAIT_UPDATE = self._update

    def test_configure_sets_channel_and_clears_table(self):
        rc = FakeRC()
        rc.table["stale"] = {"sig_name": "stale", "value": 1}
        t = Rs485Transport(rc, rc_lock=None)
        t.configure(chn=1, slave_id=1, baudrate=115200)
        self.assertEqual(t.chn, 1)
        self.assertEqual(rc.table, {})
        self.assertEqual(rc.configured[0], ("pin", (2, 1)))
        self.assertEqual(rc.configured[1], ("mode", (1, 0)))
        self.assertEqual(rc.configured[2][0], "comm")

    def test_read_reg_single_entry_protocol(self):
        rc = FakeRC(values={8: 1002})
        t = Rs485Transport(rc, rc_lock=None)
        self.assertEqual(t.read_register(8), 1002)
        self.assertEqual(rc.adds, ["_rd"])
        self.assertEqual(rc.updates, [{"sig_name": "_rd", "frequency": 5}])
        self.assertEqual(rc.deleted, ["_rd"])
        self.assertEqual(rc.table, {})
        self.assertEqual(rc.max_table_len, 1)

    def test_read_reg_retries_then_returns_none(self):
        rc = FakeRC(drop_adds=True)
        t = Rs485Transport(rc, rc_lock=None)
        self.assertIsNone(t.read_register(8))
        self.assertEqual(len(rc.adds), 2)
        self.assertEqual(rc.deleted, ["_rd", "_rd"])
        self.assertEqual(rc.table, {})

    def test_motion_active_suppresses_read(self):
        rc = FakeRC(values={8: 1002})
        moving = {"active": True}
        t = Rs485Transport(rc, rc_lock=None, motion_active=lambda: moving["active"])
        self.assertIsNone(t.read_register(8))
        self.assertEqual(rc.adds, [])
        moving["active"] = False
        self.assertEqual(t.read_register(8), 1002)

    def test_write_frame_returns_sdk_code(self):
        rc = FakeRC()
        rc.send_code = 3
        t = Rs485Transport(rc, rc_lock=None)
        t.configure()
        self.assertEqual(t.write_frame(b"\x01\x02"), 3)
        self.assertEqual(rc.sent[-1], (1, b"\x01\x02"))


class TestRs485JsonOps(unittest.TestCase):
    def setUp(self):
        import jaka_arm.rs485 as mod
        self._mod = mod
        self._add = mod.READ_WAIT_ADD
        self._update = mod.READ_WAIT_UPDATE
        mod.READ_WAIT_ADD = 0
        mod.READ_WAIT_UPDATE = 0
        patch("jaka_arm.rs485.time.sleep").start()
        self.addCleanup(patch.stopall)

    def tearDown(self):
        self._mod.READ_WAIT_ADD = self._add
        self._mod.READ_WAIT_UPDATE = self._update

    def test_configure_write_and_read(self):
        rc = FakeRC(values={8: 500})
        t = Rs485Transport(rc, rc_lock=None)
        ok, message, payload = handle_request(
            t, '{"op":"configure","chn":1,"slave_id":1,"baudrate":115200}'
        )
        self.assertTrue(ok)
        self.assertEqual(payload, {})
        ok, message, payload = handle_request(
            t, '{"op":"write","payload_hex":"010602"}'
        )
        self.assertTrue(ok)
        self.assertEqual(payload, {"code": 0})
        ok, message, payload = handle_request(
            t, '{"op":"read_register","addr":8}'
        )
        self.assertTrue(ok)
        self.assertEqual(payload, {"value": 500})

    def test_read_busy_while_motion_active(self):
        rc = FakeRC(values={8: 500})
        t = Rs485Transport(rc, rc_lock=None)
        ok, message, payload = handle_request(
            t, '{"op":"read_register","addr":8}', motion_active=True
        )
        self.assertFalse(ok)
        self.assertIn("BUSY", message)
        self.assertEqual(rc.adds, [])

    def test_read_busy_when_motion_starts_mid_read(self):
        rc = FakeRC(values={8: 500})
        moving = {"active": False}
        t = Rs485Transport(
            rc, rc_lock=None, motion_active=lambda: moving["active"]
        )

        def sleep_and_start_motion(_seconds):
            moving["active"] = True

        with patch("jaka_arm.rs485.time.sleep",
                   side_effect=sleep_and_start_motion):
            ok, message, payload = handle_request(
                t, '{"op":"read_register","addr":8}'
            )
        self.assertFalse(ok)
        self.assertEqual(message, "BUSY: arm motion is active")
        self.assertEqual(payload, {})

    def test_bad_request_is_rejected(self):
        t = Rs485Transport(FakeRC(), rc_lock=None)
        for payload in ("not-json", "[]", '{"op":"nope"}', '{"op":"write"}'):
            ok, message, _ = handle_request(t, payload)
            self.assertFalse(ok, payload)
            self.assertTrue(message)


if __name__ == "__main__":
    unittest.main()
