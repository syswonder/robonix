# SPDX-License-Identifier: MulanPSL-2.0
"""No-hardware unit tests for the LinkerHand O6 primitive."""
from __future__ import annotations

import json
import os
import queue
import sys
import threading
import time
import unittest
from unittest import mock

import can
from robonix_api import Err, Ok

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from linker_o6 import protocol  # noqa: E402
from linker_o6.backend_can import CanHandBackend  # noqa: E402
from linker_o6.backend_jaka_rs485 import (  # noqa: E402
    ArmBusyError,
    JakaRs485HandBackend,
)
from linker_o6.backend_rs485 import Rs485HandBackend  # noqa: E402

import linker_o6.main as hand_main  # noqa: E402
import hand_pb2  # noqa: E402

AXIS_NAMES = list(protocol.AXIS_NAMES)


# ── protocol ──────────────────────────────────────────────────────────────────
class ProtocolTest(unittest.TestCase):
    def test_position_is_inverted(self):
        self.assertEqual(protocol.pos_to_raw(0.0), 255)
        self.assertEqual(protocol.pos_to_raw(1.0), 0)
        self.assertAlmostEqual(protocol.raw_to_pos(255), 0.0)
        self.assertAlmostEqual(protocol.raw_to_pos(0), 1.0)
        self.assertAlmostEqual(protocol.raw_to_pos(127.5), 0.5)

    def test_limits_are_not_inverted(self):
        self.assertEqual(protocol.limit_to_raw(0.0), 0)
        self.assertEqual(protocol.limit_to_raw(1.0), 255)
        self.assertAlmostEqual(protocol.raw_to_limit(0), 0.0)
        self.assertAlmostEqual(protocol.raw_to_limit(255), 1.0)

    def test_decode_faults(self):
        self.assertEqual(protocol.decode_faults([0] * 6), [])
        faults = protocol.decode_faults([0, 1, 0, 2, 0, 4])
        self.assertEqual(
            faults,
            [
                "thumb_cmc_yaw: motor fault code 1 (current overload)",
                "middle_mcp_pitch: motor fault code 2 (over-temperature)",
                "pinky_mcp_pitch: motor fault code 4 (over/under-voltage)",
            ],
        )
        self.assertEqual(
            protocol.decode_faults([0, 0, 0, 0, 9, 0]),
            ["ring_mcp_pitch: motor fault code 9"],
        )
        with self.assertRaises(ValueError):
            protocol.decode_faults([0, 1, 2])

    def test_crc16_known_vector(self):
        # Standard Modbus RTU check: 01 03 00 00 00 0A -> CRC 0xCD 0xC5 (LE: C5 CD)
        self.assertEqual(protocol.modbus_crc16(bytes([1, 3, 0, 0, 0, 10])), b"\xc5\xcd")

    def test_build_fc10_frame(self):
        frame = protocol.build_fc10_frame(0x27, 12, [1, 2, 3, 4, 5, 6])
        self.assertEqual(frame[0], 0x27)
        self.assertEqual(frame[1], 0x10)
        self.assertEqual(frame[2:4], (12).to_bytes(2, "big"))
        self.assertEqual(frame[4:6], (6).to_bytes(2, "big"))
        self.assertEqual(frame[6], 12)
        self.assertEqual(frame[7:19], b"".join(v.to_bytes(2, "big") for v in range(1, 7)))
        self.assertEqual(frame[19:], protocol.modbus_crc16(frame[:19]))
        self.assertEqual(len(frame), 21)

    def test_hand_ids(self):
        self.assertEqual(protocol.HAND_IDS, {"right": 0x27, "left": 0x28})

    def test_register_map(self):
        self.assertEqual(protocol.REG_ANGLE, 0)
        self.assertEqual(protocol.REG_TORQUE, 6)
        self.assertEqual(protocol.REG_SPEED, 12)
        self.assertEqual(protocol.REG_TEMP, 18)
        self.assertEqual(protocol.REG_FAULT, 24)
        self.assertEqual(protocol.REG_DOF, 30)
        self.assertEqual(protocol.REG_MODEL, 31)
        self.assertEqual(protocol.REG_DIRECTION, 38)


# ── CAN backend ───────────────────────────────────────────────────────────────
class FakeBus:
    """In-memory CAN bus: replies to query commands from the receive loop."""

    def __init__(self, hand_id=0x27, position=None, faults=None, respond=True):
        self.hand_id = hand_id
        self.position = position if position is not None else [255] * 6
        self.faults = faults if faults is not None else [0] * 6
        self.respond = respond
        self.inbox: queue.Queue = queue.Queue()
        self.sent = []
        self.closed = False

    def send(self, msg):
        self.sent.append(list(msg.data))
        if not self.respond:
            return
        cmd = msg.data[0]
        payload = {0x01: self.position, 0x35: self.faults}.get(cmd)
        if payload is not None:
            data = [cmd] + list(payload)
            self.inbox.put(
                can.Message(arbitration_id=self.hand_id, data=data, is_extended_id=False)
            )

    def recv(self, timeout=None):
        try:
            return self.inbox.get(timeout=timeout)
        except queue.Empty:
            return None

    def shutdown(self):
        self.closed = True


class CanBackendTest(unittest.TestCase):
    def make(self, bus):
        hand = CanHandBackend(hand_type="right", can_iface="can0", bus=bus)
        self.addCleanup(hand.close)
        return hand

    def test_read_joint_pos_returns_fresh_reply(self):
        bus = FakeBus(position=[255] * 6)
        hand = self.make(bus)
        self.assertEqual(hand.read_joint_pos(timeout=0.5), [0.0] * 6)

    def test_read_joint_pos_times_out_without_reply(self):
        bus = FakeBus(respond=False)
        hand = self.make(bus)
        with self.assertRaises(TimeoutError):
            hand.read_joint_pos(timeout=0.05)

    def test_read_joint_pos_rejects_short_reply(self):
        bus = FakeBus(position=[255, 255, 255])
        hand = self.make(bus)
        with self.assertRaises(ValueError):
            hand.read_joint_pos(timeout=0.5)

    def test_read_faults(self):
        bus = FakeBus(faults=[0, 1, 0, 0, 0, 0])
        hand = self.make(bus)
        self.assertEqual(hand.read_faults(timeout=0.5), [0, 1, 0, 0, 0, 0])

    def test_set_joint_pos_encodes_inverted_raw(self):
        bus = FakeBus()
        hand = self.make(bus)
        hand.set_joint_pos([0.0, 1.0, 0.5, 0.0, 1.0, 0.0])
        self.assertEqual(bus.sent[-1][0], 0x01)
        raw = bus.sent[-1][1:]
        self.assertEqual(raw[0], 255)
        self.assertEqual(raw[1], 0)
        self.assertEqual(raw[2], 128)
        self.assertEqual(len(raw), 6)

    def test_set_speed_and_torque_use_non_inverted_raw(self):
        bus = FakeBus()
        hand = self.make(bus)
        hand.set_speed([1.0] * 6)
        self.assertEqual(bus.sent[-1][0], 0x05)
        self.assertEqual(bus.sent[-1][1:], [255] * 6)
        hand.set_torque([0.0] * 6)
        self.assertEqual(bus.sent[-1][0], 0x02)
        self.assertEqual(bus.sent[-1][1:], [0] * 6)

    def test_left_hand_uses_its_own_id(self):
        bus = FakeBus(hand_id=0x28)
        hand = CanHandBackend(hand_type="left", bus=bus)
        self.addCleanup(hand.close)
        self.assertEqual(hand.can_id, 0x28)
        self.assertEqual(hand.read_joint_pos(timeout=0.5), [0.0] * 6)

    def test_rejects_bad_hand_type(self):
        with self.assertRaises(ValueError):
            CanHandBackend(hand_type="middle", bus=FakeBus())

    def test_constructor_brings_can_iface_up_when_bus_not_injected(self):
        bus = FakeBus()
        with (
            mock.patch("linker_o6.backend_can.ensure_can_up") as ensure_up,
            mock.patch("can.interface.Bus", return_value=bus) as bus_cls,
        ):
            hand = CanHandBackend(hand_type="right", can_iface="can0", baudrate=1_000_000)
            self.addCleanup(hand.close)
        ensure_up.assert_called_once_with("can0", 1_000_000)
        bus_cls.assert_called_once_with(
            channel="can0", interface="socketcan", bitrate=1_000_000
        )

    def test_get_speed_and_torque_fall_back_to_persistent_limits(self):
        bus = FakeBus(respond=False)
        hand = self.make(bus)
        hand.set_speed([0.25] * 6)
        hand.set_torque([0.75] * 6)
        self.assertEqual(hand.get_speed(timeout=0.05), [0.25] * 6)
        self.assertEqual(hand.get_torque(timeout=0.05), [0.75] * 6)


# ── RS485 backend ─────────────────────────────────────────────────────────────
class FakeRsp:
    def __init__(self, registers=None, error=False):
        self.registers = list(registers or [])
        self._error = error

    def isError(self):
        return self._error


class FakeModbusClient:
    def __init__(self, angles=None, faults=None, dof=6, fail_reads=False):
        self.angles = angles if angles is not None else [255] * 6
        self.faults = faults if faults is not None else [0] * 6
        self.dof = dof
        self.fail_reads = fail_reads
        self.writes = []
        self.closed = False

    def read_input_registers(self, address, count, device_id):
        if self.fail_reads:
            return FakeRsp(error=True)
        if address == protocol.REG_DOF:
            return FakeRsp([self.dof])
        if address == protocol.REG_ANGLE:
            return FakeRsp(self.angles)
        if address == protocol.REG_FAULT:
            return FakeRsp(self.faults)
        return FakeRsp(error=True)

    def write_registers(self, address, values, device_id):
        self.writes.append((address, list(values)))
        return FakeRsp()

    def close(self):
        self.closed = True


class Rs485BackendTest(unittest.TestCase):
    def make(self, client):
        hand = Rs485HandBackend(
            port="/dev/null", hand_type="right", baudrate=115200,
            client=client, frame_gap_s=0.0,
        )
        self.addCleanup(hand.close)
        return hand

    def test_connect_verifies_dof(self):
        client = FakeModbusClient(dof=6)
        self.make(client)
        with self.assertRaises(RuntimeError):
            Rs485HandBackend(port="/dev/null", client=FakeModbusClient(dof=5), frame_gap_s=0.0)

    def test_pymodbus_client_uses_device_id_not_slave(self):
        import inspect
        from pymodbus.client import ModbusSerialClient

        for method in (ModbusSerialClient.read_input_registers, ModbusSerialClient.write_registers):
            params = inspect.signature(method).parameters
            self.assertIn("device_id", params)
            self.assertNotIn("slave", params)

    def test_read_joint_pos(self):
        client = FakeModbusClient(angles=[255, 0, 128, 0, 255, 255])
        hand = self.make(client)
        pos = hand.read_joint_pos()
        self.assertAlmostEqual(pos[0], 0.0)
        self.assertAlmostEqual(pos[1], 1.0)
        self.assertAlmostEqual(pos[2], 1.0 - 128 / 255.0)

    def test_read_joint_pos_raises_on_failure(self):
        hand = Rs485HandBackend(
            port="/dev/null", client=FakeModbusClient(), frame_gap_s=0.0
        )
        hand._client = FakeModbusClient(fail_reads=True)
        with self.assertRaises(TimeoutError):
            hand.read_joint_pos()

    def test_read_faults(self):
        client = FakeModbusClient(faults=[0, 1, 0, 0, 0, 0])
        hand = self.make(client)
        self.assertEqual(hand.read_faults(), [0, 1, 0, 0, 0, 0])

    def test_set_joint_pos_writes_three_frames_in_order(self):
        client = FakeModbusClient()
        hand = self.make(client)
        client.writes.clear()
        hand.set_joint_pos([0.0, 1.0, 0.5, 0.0, 1.0, 0.0])
        self.assertEqual([addr for addr, _ in client.writes], [12, 6, 0])
        self.assertEqual(client.writes[0][1], [200] * 6)
        self.assertEqual(client.writes[1][1], [200] * 6)
        self.assertEqual(client.writes[2][1], [255, 0, 128, 255, 0, 255])

    def test_persistent_limits_used_by_motion(self):
        client = FakeModbusClient()
        hand = self.make(client)
        hand.set_speed([0.0] * 6)
        hand.set_torque([1.0] * 6)
        self.assertEqual(hand.get_speed(), [0.0] * 6)
        self.assertEqual(hand.get_torque(), [1.0] * 6)
        client.writes.clear()
        hand.set_joint_pos([0.0] * 6)
        self.assertEqual(client.writes[0], (12, [0] * 6))
        self.assertEqual(client.writes[1], (6, [255] * 6))


# ── JAKA RS485 backend ────────────────────────────────────────────────────────
class FakeRpcResponse:
    def __init__(self, ok=True, message="", result_json="{}"):
        self.ok = ok
        self.message = message
        self.result_json = result_json


class FakeJakaRpc:
    """In-memory stand-in for RobonixPrimitiveJakaRs485Stub."""

    def __init__(self, position=None, fault=None, busy=False, drop_zero=False):
        self.position = position if position is not None else [255] * 6
        self.fault = fault if fault is not None else [0] * 6
        self.busy = busy
        self.drop_zero = drop_zero  # first zero read returns None (dropped reply)
        self.calls = []
        self.regs = {}
        for i, v in enumerate(self.position):
            self.regs[protocol.REG_ANGLE + i] = v
        for i, v in enumerate(self.fault):
            self.regs[protocol.REG_FAULT + i] = v
        self.zero_seen = set()

    def Rs485(self, request, timeout=None):
        payload = json.loads(request.request_json)
        self.calls.append(payload)
        op = payload.get("op")
        if op == "configure":
            return FakeRpcResponse(result_json=json.dumps({"ok": True}))
        if self.busy:
            return FakeRpcResponse(ok=False, message="BUSY: channel in use")
        if op == "read_register":
            addr = payload["addr"]
            value = self.regs.get(addr)
            return FakeRpcResponse(result_json=json.dumps({"value": value}))
        if op == "write":
            return FakeRpcResponse(result_json=json.dumps({"ok": True}))
        return FakeRpcResponse(ok=False, message="unknown op")


class JakaRs485BackendTest(unittest.TestCase):
    def make(self, rpc, **kwargs):
        return JakaRs485HandBackend(
            arm_provider_id="arm", hand_type="right", rpc_client=rpc,
            frame_delay_s=0.0, **kwargs,
        )

    def test_configure_sent_at_connect(self):
        rpc = FakeJakaRpc()
        self.make(rpc, rs485_chn=1, baudrate=115200)
        self.assertEqual(rpc.calls[0]["op"], "configure")
        self.assertEqual(rpc.calls[0]["slave_id"], 0x27)
        self.assertEqual(rpc.calls[0]["chn"], 1)
        self.assertEqual(rpc.calls[0]["baudrate"], 115200)

    def test_read_joint_pos(self):
        rpc = FakeJakaRpc(position=[255, 0, 128, 0, 255, 255])
        hand = self.make(rpc)
        pos = hand.read_joint_pos()
        self.assertAlmostEqual(pos[0], 0.0)
        self.assertAlmostEqual(pos[1], 1.0)
        self.assertAlmostEqual(pos[2], 1.0 - 128 / 255.0)
        reads = [c for c in rpc.calls if c["op"] == "read_register"]
        self.assertEqual(
            reads[0],
            {
                "op": "read_register", "addr": 0, "sig_type": 4,
                "retries": 2, "wait_add_s": 0.1, "wait_update_s": 0.05,
            },
        )

    def test_read_joint_pos_busy(self):
        rpc = FakeJakaRpc(busy=True)
        hand = self.make(rpc)
        with self.assertRaises(ArmBusyError):
            hand.read_joint_pos()

    def test_read_joint_pos_none_raises_timeout(self):
        rpc = FakeJakaRpc()
        rpc.regs = {protocol.REG_ANGLE + i: 255 for i in range(6)}
        rpc.regs[protocol.REG_ANGLE] = None
        hand = self.make(rpc)
        with self.assertRaises(TimeoutError):
            hand.read_joint_pos()

    def test_zero_confirmation_rereads(self):
        # Every 0 angle is re-read once to distinguish a dropped answer from a
        # real fully-flexed axis.
        rpc = FakeJakaRpc(position=[0, 255, 255, 255, 255, 255])
        hand = self.make(rpc)
        pos = hand.read_joint_pos()
        self.assertAlmostEqual(pos[0], 1.0)
        zero_reads = [
            c for c in rpc.calls
            if c["op"] == "read_register" and c["addr"] == protocol.REG_ANGLE
        ]
        self.assertEqual(len(zero_reads), 2)

    def test_zero_confirmation_uses_second_value(self):
        rpc = FakeJakaRpc(position=[0] * 6)
        # first angle read is 0 (dropped answer), re-read returns 200 -> 200
        state = {"n": 0}

        def fake_rpc(request, timeout=None):
            payload = json.loads(request.request_json)
            rpc.calls.append(payload)
            if payload["op"] == "configure":
                return FakeRpcResponse(result_json='{"ok": true}')
            if payload["op"] == "read_register":
                addr = payload["addr"]
                if addr == protocol.REG_ANGLE and state["n"] == 0:
                    state["n"] += 1
                    return FakeRpcResponse(result_json='{"value": 0}')
                if addr == protocol.REG_ANGLE:
                    return FakeRpcResponse(result_json='{"value": 200}')
                return FakeRpcResponse(result_json='{"value": 255}')
            return FakeRpcResponse(result_json='{"ok": true}')

        rpc.Rs485 = fake_rpc
        hand = self.make(rpc)
        pos = hand.read_joint_pos()
        self.assertAlmostEqual(pos[0], 1.0 - 200 / 255.0)

    def test_read_faults(self):
        rpc = FakeJakaRpc(fault=[0, 1, 0, 0, 0, 0])
        hand = self.make(rpc)
        self.assertEqual(hand.read_faults(), [0, 1, 0, 0, 0, 0])
        reads = [c for c in rpc.calls if c["op"] == "read_register"]
        self.assertEqual([c["addr"] for c in reads], [24, 25, 26, 27, 28, 29])

    def test_read_faults_busy(self):
        rpc = FakeJakaRpc(busy=True)
        hand = self.make(rpc)
        with self.assertRaises(ArmBusyError):
            hand.read_faults()

    def test_set_joint_pos_writes_three_frames(self):
        rpc = FakeJakaRpc()
        hand = self.make(rpc)
        rpc.calls.clear()
        hand.set_joint_pos([0.0, 1.0, 0.5, 0.0, 1.0, 0.0])
        writes = [c for c in rpc.calls if c["op"] == "write"]
        self.assertEqual(len(writes), 3)
        for w in writes:
            self.assertEqual(set(w), {"op", "payload_hex"})
        frames = [bytes.fromhex(w["payload_hex"]) for w in writes]
        self.assertEqual(frames[0][2:4], (12).to_bytes(2, "big"))  # speed
        self.assertEqual(frames[1][2:4], (6).to_bytes(2, "big"))   # torque
        self.assertEqual(frames[2][2:4], (0).to_bytes(2, "big"))   # angle
        for frame in frames:
            self.assertEqual(frame[0], 0x27)
            self.assertEqual(frame[1], 0x10)
        self.assertEqual(frames[2], protocol.build_fc10_frame(0x27, 0, [255, 0, 128, 255, 0, 255]))

    def test_persistent_limits(self):
        rpc = FakeJakaRpc()
        hand = self.make(rpc)
        hand.set_speed([0.0] * 6)
        hand.set_torque([1.0] * 6)
        self.assertEqual(hand.get_speed(), [0.0] * 6)
        self.assertEqual(hand.get_torque(), [1.0] * 6)
        rpc.calls.clear()
        hand.set_joint_pos([0.0] * 6)
        frames = [bytes.fromhex(c["payload_hex"]) for c in rpc.calls if c["op"] == "write"]
        self.assertEqual(frames[0][7:19], bytes([0, 0] * 6))
        self.assertEqual(frames[1][7:19], bytes([0, 255] * 6))
        self.assertEqual(frames[2][7:19], bytes([0, 255] * 6))


# ── config resolution ─────────────────────────────────────────────────────────
class ResolveConfigTest(unittest.TestCase):
    def setUp(self):
        self._saved = dict(os.environ)
        for key in (
            "O6_HAND_TRANSPORT", "O6_HAND_TYPE", "D1_HAND_TYPE", "O6_HAND_CAN",
            "D1_HAND_CAN", "O6_HAND_PORT", "O6_HAND_BAUD", "O6_HAND_ARM_PROVIDER",
            "O6_HAND_RS485_CHN",
        ):
            os.environ.pop(key, None)
        self.addCleanup(self._restore_env)

    def _restore_env(self):
        os.environ.clear()
        os.environ.update(self._saved)

    def test_defaults_to_can(self):
        conf = hand_main.resolve_config({})
        self.assertEqual(conf["transport"], "can")
        self.assertEqual(conf["hand_type"], "right")
        self.assertEqual(conf["can_iface"], "can0")
        self.assertEqual(conf["baudrate"], 1_000_000)
        self.assertEqual(conf["slave_id"], 0x27)

    def test_d1_env_defaults(self):
        os.environ["D1_HAND_TYPE"] = "left"
        os.environ["D1_HAND_CAN"] = "can1"
        conf = hand_main.resolve_config({})
        self.assertEqual(conf["hand_type"], "left")
        self.assertEqual(conf["can_iface"], "can1")
        self.assertEqual(conf["slave_id"], 0x28)

    def test_rs485_selected_when_port_set(self):
        conf = hand_main.resolve_config({"modbus_port": "/dev/ttyUSB0"})
        self.assertEqual(conf["transport"], "rs485")
        self.assertEqual(conf["baudrate"], 115200)
        self.assertEqual(conf["port"], "/dev/ttyUSB0")

    def test_rs485_from_env_port(self):
        os.environ["O6_HAND_PORT"] = "/dev/ttyACM0"
        conf = hand_main.resolve_config({})
        self.assertEqual(conf["transport"], "rs485")
        self.assertEqual(conf["port"], "/dev/ttyACM0")

    def test_jaka_selected_when_arm_provider_set(self):
        conf = hand_main.resolve_config({"arm_provider_id": "jaka_arm"})
        self.assertEqual(conf["transport"], "jaka_rs485")
        self.assertEqual(conf["baudrate"], 115200)
        self.assertEqual(conf["arm_provider_id"], "jaka_arm")

    def test_explicit_transport_wins(self):
        conf = hand_main.resolve_config(
            {"transport": "can", "modbus_port": "/dev/ttyUSB0"}
        )
        self.assertEqual(conf["transport"], "can")

    def test_speed_values_over_one_are_normalized(self):
        conf = hand_main.resolve_config({"speed": [255] * 6, "torque": [0.5] * 6})
        self.assertEqual(conf["speed"], [1.0] * 6)
        self.assertEqual(conf["torque"], [0.5] * 6)


# ── gRPC handlers ─────────────────────────────────────────────────────────────
class FakeHand:
    def __init__(self, positions=None, faults=None, fail=None, hand_id="fake"):
        self.positions = positions if positions is not None else [[0.0] * 6, [0.0] * 6]
        self.faults = faults if faults is not None else [0] * 6
        self.fail = fail
        self.position_reads = 0
        self.fault_reads = 0
        self.speed = [0.5] * 6
        self.torque = [0.5] * 6
        self.commanded = None
        self.closed = False
        self.hand_id = hand_id
        self.first_read = threading.Event()

    def read_joint_pos(self):
        if self.fail == "position":
            raise TimeoutError("no position reply")
        idx = min(self.position_reads, len(self.positions) - 1)
        self.position_reads += 1
        self.first_read.set()
        return list(self.positions[idx])

    def read_faults(self):
        if self.fail == "fault":
            raise TimeoutError("no fault reply")
        self.fault_reads += 1
        return list(self.faults)

    def get_speed(self):
        return list(self.speed)

    def get_torque(self):
        return list(self.torque)

    def set_joint_pos(self, positions):
        self.commanded = list(positions)

    def set_speed(self, speed):
        self.speed = list(speed)

    def set_torque(self, torque):
        self.torque = list(torque)

    def close(self):
        self.closed = True


class HandlerTestBase(unittest.TestCase):
    def setUp(self):
        self._saved_hand = hand_main._hand
        self._saved_targets = list(hand_main._targets)
        self._saved_window = hand_main._MOTION_WINDOW_S
        hand_main._hand = None
        hand_main._targets[:] = [0.0] * 6
        hand_main._MOTION_WINDOW_S = 0.0

    def tearDown(self):
        hand_main._MOTION_WINDOW_S = self._saved_window
        hand_main._hand = self._saved_hand
        hand_main._targets[:] = self._saved_targets

    def read_state(self):
        return hand_main.get_state(hand_pb2.GetHandState_Request(), None)


class HandlerTest(HandlerTestBase):
    def test_info_lists_six_axes(self):
        hand_main._hand = FakeHand()
        resp = hand_main.info(hand_pb2.GetHandInfo_Request(), None)
        self.assertTrue(resp.ok)
        self.assertEqual([j.name for j in resp.joints], AXIS_NAMES)
        self.assertEqual([j.finger for j in resp.joints], [a[1] for a in protocol.AXES])
        self.assertEqual([j.type for j in resp.joints], [a[2] for a in protocol.AXES])

    def test_info_not_initialized(self):
        resp = hand_main.info(hand_pb2.GetHandInfo_Request(), None)
        self.assertFalse(resp.ok)
        self.assertIn("not initialized", resp.message)

    def test_move_joint(self):
        fake = FakeHand()
        hand_main._hand = fake
        resp = hand_main.move_joint(
            hand_pb2.MoveJoint_Request(
                targets=[hand_pb2.JointValue(name="index_mcp_pitch", value=0.25)]
            ),
            None,
        )
        self.assertTrue(resp.ok)
        self.assertEqual(fake.commanded, [0.0, 0.0, 0.25, 0.0, 0.0, 0.0])

    def test_move_joint_rejects_unknown(self):
        hand_main._hand = FakeHand()
        resp = hand_main.move_joint(
            hand_pb2.MoveJoint_Request(
                targets=[hand_pb2.JointValue(name="no_such_axis", value=0.25)]
            ),
            None,
        )
        self.assertFalse(resp.ok)
        self.assertIn("unknown axis name", resp.message)

    def test_move_joint_rejects_out_of_range(self):
        hand_main._hand = FakeHand()
        resp = hand_main.move_joint(
            hand_pb2.MoveJoint_Request(
                targets=[hand_pb2.JointValue(name="thumb_cmc_pitch", value=1.5)]
            ),
            None,
        )
        self.assertFalse(resp.ok)

    def test_limit_handlers(self):
        fake = FakeHand()
        hand_main._hand = fake
        speed = hand_main.set_joint_speed_limits(
            hand_pb2.SetJointSpeedLimits_Request(
                limits=[hand_pb2.JointValue(name="thumb_cmc_pitch", value=0.8)]
            ),
            None,
        )
        torque = hand_main.set_joint_torque_limits(
            hand_pb2.SetJointTorqueLimits_Request(
                limits=[hand_pb2.JointValue(name="pinky_mcp_pitch", value=0.1)]
            ),
            None,
        )
        self.assertTrue(speed.ok)
        self.assertTrue(torque.ok)
        self.assertEqual(fake.speed, [0.8, 0.5, 0.5, 0.5, 0.5, 0.5])
        self.assertEqual(fake.torque, [0.5, 0.5, 0.5, 0.5, 0.5, 0.1])

    def test_get_state_stationary(self):
        values = [0.0, 0.25, 0.5, 0.75, 1.0, 0.125]
        fake = FakeHand(positions=[values, list(values)])
        hand_main._hand = fake
        resp = self.read_state()
        self.assertTrue(resp.ok)
        self.assertEqual([j.name for j in resp.state.joints], AXIS_NAMES)
        self.assertEqual([j.value for j in resp.state.joints], values)
        self.assertFalse(resp.moving)
        self.assertEqual(fake.position_reads, 2)
        self.assertEqual(fake.fault_reads, 1)
        self.assertFalse(resp.contact_forces_valid)
        self.assertEqual(list(resp.contacts), [])

    def test_get_state_moving(self):
        first = [0.0] * 6
        second = [0.0] * 6
        second[2] = 1.0 / 255.0
        hand_main._hand = FakeHand(positions=[first, second])
        resp = self.read_state()
        self.assertTrue(resp.ok)
        self.assertTrue(resp.moving)

    def test_get_state_faults(self):
        hand_main._hand = FakeHand(positions=[[0.2] * 6, [0.2] * 6], faults=[0, 1, 0, 2, 0, 4])
        resp = self.read_state()
        self.assertTrue(resp.ok)
        self.assertEqual(len(resp.faults), 3)

    def test_get_state_not_initialized(self):
        resp = self.read_state()
        self.assertFalse(resp.ok)
        self.assertIn("not initialized", resp.message)

    def test_get_state_position_failure(self):
        hand_main._hand = FakeHand(fail="position")
        resp = self.read_state()
        self.assertFalse(resp.ok)
        self.assertIn("read state failed", resp.message)

    def test_get_state_short_reply(self):
        hand_main._hand = FakeHand(positions=[[0.1, 0.2, 0.3], [0.1, 0.2, 0.3]])
        resp = self.read_state()
        self.assertFalse(resp.ok)
        self.assertIn("expected 6 axes", resp.message)

    def test_get_state_releases_lock_during_motion_window(self):
        hand_main._MOTION_WINDOW_S = 0.3
        fake = FakeHand()
        hand_main._hand = fake
        result = {}

        def run():
            result["resp"] = self.read_state()

        thread = threading.Thread(target=run)
        thread.start()
        self.assertTrue(fake.first_read.wait(1.0))
        # During the motion-window sleep the lock must be free.
        acquired = hand_main._lock.acquire(timeout=0.1)
        if acquired:
            hand_main._lock.release()
        thread.join(timeout=2.0)
        self.assertTrue(acquired, "get_state held _lock during the motion window")
        self.assertTrue(result["resp"].ok)


# ── lifecycle ─────────────────────────────────────────────────────────────────
_CAN_CONF = {
    "transport": "can", "hand_type": "right", "can_iface": "can0",
    "baudrate": 1_000_000, "port": "", "slave_id": 0x27,
    "arm_provider_id": "", "rs485_chn": 1, "speed": None, "torque": None,
}


class LifecycleTest(HandlerTestBase):
    def _init_with(self, fake):
        with (
            mock.patch.object(hand_main, "resolve_config", return_value=dict(_CAN_CONF)),
            mock.patch.object(hand_main, "_open_backend", return_value=fake),
        ):
            return hand_main.init({})

    def test_init_fails_when_position_read_fails(self):
        fake = FakeHand(fail="position")
        res = self._init_with(fake)
        self.assertIsInstance(res, Err)
        self.assertIn("no position reply", res.message)
        self.assertTrue(fake.closed)
        self.assertIsNone(hand_main._hand)

    def test_init_fails_on_short_position_read(self):
        fake = FakeHand(positions=[[0.1, 0.2, 0.3], [0.1, 0.2, 0.3]])
        res = self._init_with(fake)
        self.assertIsInstance(res, Err)
        self.assertIn("expected 6 axes", res.message)
        self.assertTrue(fake.closed)
        self.assertIsNone(hand_main._hand)

    def test_init_seeds_targets_from_position(self):
        fake = FakeHand(positions=[[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]])
        res = self._init_with(fake)
        self.assertIsInstance(res, Ok)
        self.assertEqual(hand_main._targets, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def test_shutdown_opens_hand_before_closing(self):
        order = []

        class OrderHand(FakeHand):
            def set_joint_pos(self, positions):
                order.append(("set_joint_pos", list(positions)))

            def close(self):
                order.append(("close", None))
                super().close()

        fake = OrderHand()
        hand_main._hand = fake
        res = hand_main.shutdown()
        self.assertIsInstance(res, Ok)
        self.assertEqual(order, [("set_joint_pos", [0.0] * 6), ("close", None)])
        self.assertTrue(fake.closed)

    def test_shutdown_still_closes_if_open_fails(self):
        order = []

        class FailOpenHand(FakeHand):
            def set_joint_pos(self, positions):
                order.append("set_joint_pos")
                raise RuntimeError("bus down")

            def close(self):
                order.append("close")
                super().close()

        fake = FailOpenHand()
        hand_main._hand = fake
        res = hand_main.shutdown()
        self.assertIsInstance(res, Ok)
        self.assertEqual(order, ["set_joint_pos", "close"])
        self.assertTrue(fake.closed)


if __name__ == "__main__":
    unittest.main()
