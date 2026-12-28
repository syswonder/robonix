# SPDX-License-Identifier: MulanPSL-2.0
import unittest

from jodell_gripper import rg
from jodell_gripper.rg import Gripper, ModbusError, Status, crc16


class FakeBus:
    """Records requests and answers with canned replies (CRC appended here)."""

    def __init__(self, *replies):
        self.replies, self.sent = list(replies), []

    def transact(self, request, want):
        self.sent.append(request.hex())
        reply = self.replies.pop(0)
        return reply + crc16(reply) if reply else b""


WRITE_OK = bytes.fromhex("091003e80001")


def status_reply(raw, position, fault=0):
    return bytes([9, 0x04, 6, 0, raw, position, fault, 0, 0])


class FrameTest(unittest.TestCase):
    """Frames from the manual (A.1 ch.7)."""

    def test_activation(self):
        bus = FakeBus(WRITE_OK, WRITE_OK, status_reply(0x31, 0))
        self.assertTrue(Gripper(bus, 9).activate(1.0).activated)
        self.assertEqual(bus.sent[:2], ["091003e800010200 00e5b8".replace(" ", ""),
                                        "091003e80001020001 2478".replace(" ", "")])

    def test_go(self):
        bus = FakeBus(bytes.fromhex("091003e80003"), bytes.fromhex("091003e80003"))
        g = Gripper(bus, 9)
        g.go(0xFF, 0xFF, 0xFF)
        g.go(0x00, 0xFF, 0xFF)
        self.assertEqual(bus.sent, ["091003e8000306 0009ff00ffff 9e95".replace(" ", ""),
                                    "091003e8000306 00090000ffff ae81".replace(" ", "")])

    def test_stop_keeps_the_gripper_activated(self):
        bus = FakeBus(WRITE_OK)
        Gripper(bus, 9).stop()
        self.assertTrue(bus.sent[0].startswith("091003e800010200 05".replace(" ", "")))

    def test_status_layout(self):
        s = Gripper(FakeBus(status_reply(0xB1, 132, 0x04)), 9).status()
        self.assertEqual((s.raw, s.position, s.fault), (0xB1, 132, 0x04))

    def test_bad_replies(self):
        for reply in (b"", bytes([9, 0x04, 6, 0, 0, 0])):
            with self.subTest(reply=reply), self.assertRaises(ModbusError):
                Gripper(FakeBus(reply), 9).status()
        with self.assertRaisesRegex(ModbusError, "exception 2"):
            Gripper(FakeBus(bytes([9, 0x84, 2])), 9).status()
        closed = rg.SerialBus.__new__(rg.SerialBus)
        closed.fd = None
        with self.assertRaisesRegex(ModbusError, "closed"):
            Gripper(closed, 9).status()
        corrupt = FakeBus()
        corrupt.transact = lambda request, want: status_reply(0x31, 0) + b"\x00\x00"
        with self.assertRaises(ModbusError):
            Gripper(corrupt, 9).status()


def raw(gsta, gto=0, obj=0):
    return obj << 6 | gsta << 4 | gto << 3 | 1


class StatusTest(unittest.TestCase):
    def test_grasp(self):
        cases = {raw(3, obj=2): rg.HOLDING, raw(3, obj=1): rg.HOLDING,
                 raw(3, obj=3): rg.NOT_HOLDING, raw(3, gto=1): rg.GRASP_UNKNOWN,
                 raw(1, obj=3): rg.GRASP_UNKNOWN, 0: rg.GRASP_UNKNOWN}
        for byte, want in cases.items():
            with self.subTest(raw=hex(byte)):
                self.assertEqual(Status(byte, 0, 0).grasp(), want)

    def test_settling_hides_the_previous_result(self):
        s = Status(raw(3, obj=3), 0, 0, settling=True)
        self.assertEqual((s.grasp(), s.motion()), (rg.GRASP_UNKNOWN, rg.MOVING))

    def test_motion(self):
        cases = {raw(3, gto=1): rg.MOVING, raw(1): rg.MOVING,
                 raw(3, gto=1, obj=2): rg.STOPPED, raw(3, obj=3): rg.STOPPED,
                 raw(3): rg.STOPPED, 0: rg.MOTION_UNKNOWN}
        for byte, want in cases.items():
            with self.subTest(raw=hex(byte)):
                self.assertEqual(Status(byte, 0, 0).motion(), want)


if __name__ == "__main__":
    unittest.main()
