# SPDX-License-Identifier: Apache-2.0
# -*- coding: utf-8 -*-
"""Unit tests for the TG-9801 register driver against a fake transport."""
import unittest

from jaka_gripper.gripper import (
    EXTIO_AI,
    EXTIO_AO,
    EXTIO_CLOSE_POS,
    EXTIO_OPEN_POS,
    REG,
    SIG_INPUT,
    Tg9801ExtIoGripper,
    Tg9801Gripper,
    crc16_modbus,
)


class FakeTransport:
    def __init__(self, values=None):
        self.values = dict(values or {})
        self.writes = []
        self.reads = []

    def write_frame(self, payload):
        self.writes.append(bytes(payload))
        return 0

    def read_register(self, addr, sig_type=3, retries=2):
        self.reads.append((addr, sig_type, retries))
        return self.values.get(addr)


class TestFrames(unittest.TestCase):
    def test_crc16_known_vector(self):
        self.assertEqual(crc16_modbus(b"123456789"), b"\x37\x4b")

    def test_grip_writes_speed_and_action(self):
        t = FakeTransport()
        g = Tg9801Gripper(t, slave_id=1)
        self.assertEqual(g.grip(1100), 0)
        frame = t.writes[0]
        self.assertEqual(frame[0], 1)
        self.assertEqual(frame[1], 0x10)
        self.assertEqual(int.from_bytes(frame[2:4], "big"), REG["adaptive_speed"])
        self.assertEqual(int.from_bytes(frame[4:6], "big"), 2)
        self.assertEqual(frame[6], 4)
        self.assertEqual(int.from_bytes(frame[7:9], "big"), 1100)
        self.assertEqual(int.from_bytes(frame[9:11], "big"), 1)
        self.assertEqual(frame[11:], crc16_modbus(frame[:11]))

    def test_release_writes_action_zero(self):
        t = FakeTransport()
        g = Tg9801Gripper(t, slave_id=2)
        g.release(900)
        frame = t.writes[0]
        self.assertEqual(frame[0], 2)
        self.assertEqual(int.from_bytes(frame[9:11], "big"), 0)

    def test_set_target_force_single_register(self):
        t = FakeTransport()
        g = Tg9801Gripper(t, slave_id=1)
        g.set_target_force(20)
        frame = t.writes[0]
        self.assertEqual(frame[1], 0x06)
        self.assertEqual(int.from_bytes(frame[2:4], "big"), REG["target_force"])
        self.assertEqual(int.from_bytes(frame[4:6], "big"), 20)


class TestReads(unittest.TestCase):
    def test_read_position_uses_holding_register(self):
        t = FakeTransport({REG["position"]: 500})
        g = Tg9801Gripper(t)
        self.assertEqual(g.read_position(), 500)
        self.assertEqual(t.reads, [(REG["position"], 3, 2)])

    def test_failed_read_is_none(self):
        g = Tg9801Gripper(FakeTransport())
        self.assertIsNone(g.read_position())

    def test_signed_force(self):
        t = FakeTransport({REG["force_fx"]: 0xFFFF, REG["force_fy"]: 0x0001})
        g = Tg9801Gripper(t)
        self.assertEqual(g.read_force_fx(), -1)
        self.assertEqual(g.read_force_fy(), 1)

    def test_grip_count_low_word_first(self):
        t = FakeTransport({REG["grip_count"]: 0x1234,
                           REG["grip_count"] + 1: 0x0001})
        g = Tg9801Gripper(t)
        self.assertEqual(g.read_grip_count(), 0x00011234)
        self.assertEqual([r[0] for r in t.reads],
                         [REG["grip_count"], REG["grip_count"] + 1])

    def test_factory_number_uses_input_registers(self):
        base = REG["factory_number"]
        t = FakeTransport({base: 3, base + 1: ord("A"),
                           base + 2: ord("B"), base + 3: ord("C"),
                           base + 4: 0, base + 5: 0})
        g = Tg9801Gripper(t)
        self.assertEqual(g.read_factory_number(), "ABC")
        self.assertTrue(all(r[1] == SIG_INPUT for r in t.reads))


class FakeExtIoTransport:
    def __init__(self, running=True, readings=None, write_code=0):
        self.running = running
        self.readings = dict(readings or {})
        self.write_code = write_code
        self.reads = []
        self.writes = []
        self.running_calls = 0

    def extio_is_running(self):
        self.running_calls += 1
        return self.running

    def extio_read_ai(self, channel, submodule_id=1):
        self.reads.append((channel, submodule_id))
        return self.readings.get(channel)

    def extio_write_ao(self, channel, value, submodule_id=1):
        self.writes.append((channel, value, submodule_id))
        return self.write_code


class TestExtIoGripper(unittest.TestCase):
    def test_configure_accepts_running_slave(self):
        t = FakeExtIoTransport(running=True)
        g = Tg9801ExtIoGripper(t, submodule_id=7)
        g.configure()
        self.assertEqual(t.running_calls, 1)

    def test_configure_rejects_stopped_slave(self):
        t = FakeExtIoTransport(running=False)
        g = Tg9801ExtIoGripper(t)
        with self.assertRaisesRegex(RuntimeError, "not running"):
            g.configure()

    def test_reads_map_to_extio_channels_and_submodule(self):
        t = FakeExtIoTransport(readings={
            EXTIO_AI["position"]: 420,
            EXTIO_AI["state"]: 2,
            EXTIO_AI["current"]: 310,
        })
        g = Tg9801ExtIoGripper(t, submodule_id=54052)
        self.assertEqual(g.read_position(), 420)
        self.assertEqual(g.read_state(), 2)
        self.assertEqual(g.read_current(), 310)
        self.assertEqual(t.reads, [
            (EXTIO_AI["position"], 54052),
            (EXTIO_AI["state"], 54052),
            (EXTIO_AI["current"], 54052),
        ])

    def test_failed_read_is_none(self):
        g = Tg9801ExtIoGripper(FakeExtIoTransport())
        self.assertIsNone(g.read_position())

    def test_read_travel_is_fixed_endpoints(self):
        g = Tg9801ExtIoGripper(FakeExtIoTransport())
        self.assertEqual(g.read_travel(), (EXTIO_CLOSE_POS, EXTIO_OPEN_POS))
        self.assertEqual(g.read_travel(), (1000, 0))

    def test_grip_writes_speed_then_action_one(self):
        t = FakeExtIoTransport()
        g = Tg9801ExtIoGripper(t, submodule_id=3)
        self.assertEqual(g.grip(1100), 0)
        self.assertEqual(t.writes, [
            (EXTIO_AO["adaptive_speed"], 1100.0, 3),
            (EXTIO_AO["action"], 1.0, 3),
        ])

    def test_release_writes_speed_then_action_zero(self):
        t = FakeExtIoTransport()
        g = Tg9801ExtIoGripper(t, submodule_id=3)
        self.assertEqual(g.release(900), 0)
        self.assertEqual(t.writes, [
            (EXTIO_AO["adaptive_speed"], 900.0, 3),
            (EXTIO_AO["action"], 0.0, 3),
        ])

    def test_grip_stops_on_speed_write_error(self):
        t = FakeExtIoTransport(write_code=5)
        g = Tg9801ExtIoGripper(t)
        self.assertEqual(g.grip(1000), 5)
        self.assertEqual(len(t.writes), 1)

    def test_release_stops_on_speed_write_error(self):
        t = FakeExtIoTransport(write_code=5)
        g = Tg9801ExtIoGripper(t)
        self.assertEqual(g.release(1000), 5)
        self.assertEqual(len(t.writes), 1)


if __name__ == "__main__":
    unittest.main()
