# SPDX-License-Identifier: MulanPSL-2.0
"""No-hardware unit tests for the LinkerHand L20 primitive."""
from __future__ import annotations

import math
import os
import subprocess
import sys
import threading
import time
import unittest
from unittest import mock

from robonix_api import Err, Ok

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from linker_l20 import can_iface, protocol  # noqa: E402
from linker_l20.backend_sdk import SdkHandBackend  # noqa: E402

import linker_l20.main as hand_main  # noqa: E402
import hand_pb2  # noqa: E402

AXIS_NAMES = list(protocol.AXIS_NAMES)


# ── protocol ──────────────────────────────────────────────────────────────────
class ProtocolTest(unittest.TestCase):
    def test_axis_table_shape(self):
        self.assertEqual(protocol.NUM_AXES, 16)
        self.assertEqual(len(protocol.AXIS_NAMES), 16)
        self.assertEqual(len(set(protocol.AXIS_NAMES)), 16)
        self.assertEqual(
            [a[0] for a in protocol.AXES],
            [
                "thumb_rotation", "thumb_roll", "thumb_root", "thumb_tip",
                "index_abd", "index_root", "index_tip",
                "middle_abd", "middle_root", "middle_tip",
                "ring_abd", "ring_root", "ring_tip",
                "pinky_abd", "pinky_root", "pinky_tip",
            ],
        )
        self.assertEqual(
            {a[1] for a in protocol.AXES},
            {"thumb", "index", "middle", "ring", "pinky"},
        )
        self.assertLessEqual({a[2] for a in protocol.AXES}, {"bend", "sway", "oppose", "other"})

    def test_pos_raw_round_trip_all_axes(self):
        for idx in range(protocol.NUM_AXES):
            for v in (0.0, 0.25, 0.5, 0.75, 1.0):
                raw = protocol.pos_to_raw(idx, v)
                self.assertGreaterEqual(raw, 0)
                self.assertLessEqual(raw, 255)
                self.assertLessEqual(abs(protocol.raw_to_pos(idx, raw) - v), 1 / 255 + 1e-9)

    def test_calibrated_polarity(self):
        # Right L20, firmware 1.0.18: every bend axis has raw 255 = extended
        # (inverted vs contract bend 0 = extended); sway axes have raw 255 =
        # toward thumb, matching the contract.
        bend = {a[0] for a in protocol.AXES if a[2] == "bend"}
        self.assertEqual(protocol.INVERTED_AXES, frozenset(bend))
        self.assertEqual(len(bend), 10)
        root = protocol.AXIS_INDEX["index_root"]
        self.assertEqual(protocol.pos_to_raw(root, 0.0), 255)
        self.assertEqual(protocol.pos_to_raw(root, 1.0), 0)
        self.assertAlmostEqual(protocol.raw_to_pos(root, 255), 0.0)
        self.assertAlmostEqual(protocol.raw_to_pos(root, 0), 1.0)
        abd = protocol.AXIS_INDEX["index_abd"]
        self.assertEqual(protocol.pos_to_raw(abd, 0.0), 0)
        self.assertEqual(protocol.pos_to_raw(abd, 1.0), 255)
        self.assertAlmostEqual(protocol.raw_to_pos(abd, 255), 1.0)
        self.assertAlmostEqual(protocol.raw_to_pos(abd, 0), 0.0)

    def test_inverted_axis_flips_its_raw_direction_only(self):
        with mock.patch.object(protocol, "INVERTED_AXES", frozenset({"index_abd"})):
            idx = protocol.AXIS_INDEX["index_abd"]
            self.assertEqual(protocol.pos_to_raw(idx, 0.0), 255)
            self.assertEqual(protocol.pos_to_raw(idx, 1.0), 0)
            self.assertAlmostEqual(protocol.raw_to_pos(idx, 0), 1.0)
            self.assertAlmostEqual(protocol.raw_to_pos(idx, 255), 0.0)
            other = protocol.AXIS_INDEX["index_root"]
            self.assertEqual(protocol.pos_to_raw(other, 0.0), 0)
            self.assertEqual(protocol.pos_to_raw(other, 1.0), 255)

    def test_finger_groups(self):
        groups = protocol.FINGER_GROUPS
        self.assertEqual(groups[("index", "bend")], [5, 6])
        self.assertEqual(groups[("thumb", "oppose")], [0])
        self.assertEqual(groups[("thumb", "other")], [1])
        self.assertEqual(groups[("thumb", "bend")], [2, 3])
        self.assertEqual(groups[("middle", "sway")], [7])
        self.assertEqual(groups[("ring", "bend")], [11, 12])
        self.assertEqual(groups[("pinky", "sway")], [13])
        # every axis is reachable through exactly one (finger, type) pair
        idxs = sorted(i for ids in groups.values() for i in ids)
        self.assertEqual(idxs, list(range(16)))

    def test_decode_faults(self):
        healthy = [() for _ in range(16)]
        self.assertEqual(protocol.decode_faults(healthy), [])
        faults = list(healthy)
        faults[0] = ("motor_communication_abnormal",)
        faults[15] = ("motor_rotor_lock", "over_current")
        self.assertEqual(
            protocol.decode_faults(faults),
            [
                "thumb_rotation: motor_communication_abnormal",
                "pinky_tip: motor_rotor_lock, over_current",
            ],
        )
        with self.assertRaises(ValueError):
            protocol.decode_faults([() for _ in range(6)])

    def test_limits_are_not_inverted(self):
        self.assertEqual(protocol.limit_to_raw(0.0), 0)
        self.assertEqual(protocol.limit_to_raw(1.0), 255)
        self.assertAlmostEqual(protocol.raw_to_limit(0), 0.0)
        self.assertAlmostEqual(protocol.raw_to_limit(255), 1.0)


# ── SDK backend (fake device) ─────────────────────────────────────────────────
class _Handle:
    def __init__(self, stage="dispatched", error=None, timeout=False):
        self._stage = stage
        self.error = error
        self._timeout = timeout

    def wait(self, timeout=None):
        _ = timeout
        if self._timeout:
            raise TimeoutError("command did not complete before the deadline")
        return self._stage


class _Sample:
    def __init__(self, raw=None, fault_statuses=None):
        if raw is not None:
            self.raw = tuple(raw)
        if fault_statuses is not None:
            self.fault_statuses = tuple(tuple(c) for c in fault_statuses)


class _Info:
    model = "L20"
    side = "left"
    serial_number = "LHT20-011-253-R-B-1-D"
    firmware_version = "1.0.10"


class FakeSdkDevice:
    def __init__(self):
        self.angles_raw = [0] * 16
        self.faults = [() for _ in range(16)]
        self.stage = "dispatched"
        self.error = None
        self.timeout = False
        self.calls = []
        self.closed = False

    def get_angles(self, timeout):
        self.calls.append(("get_angles", timeout))
        return _Sample(raw=self.angles_raw)

    def set_angles(self, values):
        self.calls.append(("set_angles", list(values)))
        return _Handle(self.stage, self.error, self.timeout)

    def get_faults(self, timeout):
        self.calls.append(("get_faults", timeout))
        return _Sample(fault_statuses=self.faults)

    def set_speeds(self, values):
        self.calls.append(("set_speeds", list(values)))
        return _Handle(self.stage, self.error, self.timeout)

    def set_current_limits(self, values):
        self.calls.append(("set_current_limits", list(values)))
        return _Handle(self.stage, self.error, self.timeout)

    def get_device_info(self, timeout):
        self.calls.append(("get_device_info", timeout))
        return _Info()

    def close(self):
        self.closed = True


class BackendSdkTest(unittest.TestCase):
    def setUp(self):
        self.dev = FakeSdkDevice()
        self.backend = SdkHandBackend(side="left", device=self.dev)

    def test_constructor_rejects_bad_side_and_baudrate(self):
        with self.assertRaises(ValueError):
            SdkHandBackend(side="middle", device=self.dev)
        with self.assertRaises(ValueError):
            SdkHandBackend(side="left", baudrate=500_000, device=self.dev)

    def test_read_joint_pos_normalizes_raw(self):
        self.dev.angles_raw = [0, 255] + [128] * 14
        pos = self.backend.read_joint_pos()
        self.assertEqual(len(pos), 16)
        self.assertAlmostEqual(pos[0], 0.0)
        self.assertAlmostEqual(pos[1], 1.0)
        # thumb_root is a bend axis (inverted); index_abd is a sway axis
        self.assertAlmostEqual(pos[2], 1.0 - 128 / 255)
        self.assertAlmostEqual(pos[4], 128 / 255)
        self.assertEqual(self.dev.calls[-1][0], "get_angles")

    def test_read_joint_pos_rejects_wrong_length(self):
        self.dev.angles_raw = [0] * 15
        with self.assertRaises(ValueError):
            self.backend.read_joint_pos()

    def test_set_joint_pos_sends_raw_ints(self):
        positions = [i / 15.0 for i in range(16)]
        self.backend.set_joint_pos(positions)
        name, sent = self.dev.calls[-1]
        self.assertEqual(name, "set_angles")
        self.assertEqual(sent, [protocol.pos_to_raw(i, v) for i, v in enumerate(positions)])
        self.assertTrue(all(type(v) is int and 0 <= v <= 255 for v in sent))

    def test_set_joint_pos_rejects_wrong_length(self):
        with self.assertRaises(ValueError):
            self.backend.set_joint_pos([0.0] * 6)

    def test_failed_or_superseded_command_raises(self):
        self.dev.stage = "failed"
        self.dev.error = "device rejected command"
        with self.assertRaises(RuntimeError) as ctx:
            self.backend.set_joint_pos([0.0] * 16)
        self.assertIn("failed", str(ctx.exception))
        self.assertIn("device rejected command", str(ctx.exception))
        self.dev.stage = "superseded"
        with self.assertRaises(RuntimeError) as ctx:
            self.backend.set_speed([0.5] * 16)
        self.assertIn("superseded", str(ctx.exception))

    def test_acknowledged_stage_is_accepted(self):
        self.dev.stage = "acknowledged"
        self.backend.set_joint_pos([0.0] * 16)
        self.assertEqual(self.dev.calls[-1][0], "set_angles")

    def test_timeout_and_unexpected_stage_raise(self):
        self.dev.stage = "failed"
        self.dev.timeout = True
        with self.assertRaises(RuntimeError) as ctx:
            self.backend.set_joint_pos([0.0] * 16)
        self.assertIn("timed out", str(ctx.exception))
        self.dev.timeout = False
        for stage in ("accepted", None, "weird"):
            self.dev.stage = stage
            with self.assertRaises(RuntimeError) as ctx:
                self.backend.set_joint_pos([0.0] * 16)
            self.assertIn("unexpected stage", str(ctx.exception))
        # failed limit commands never update the cached limits
        self.assertEqual(self.backend.get_speed(), [200 / 255.0] * 16)
        self.assertEqual(self.backend.get_torque(), [200 / 255.0] * 16)

    def test_left_side_logs_polarity_warning(self):
        with self.assertLogs("linker_l20", level="WARNING") as logs:
            SdkHandBackend(side="left", device=self.dev)
        self.assertIn("polarity", "\n".join(logs.output))

    def test_limits_use_raw_and_cache_without_readback(self):
        self.backend.set_speed([0.2] * 16)
        name, sent = self.dev.calls[-1]
        self.assertEqual(name, "set_speeds")
        self.assertEqual(sent, [round(0.2 * 255)] * 16)
        self.assertEqual(self.backend.get_speed(), [0.2] * 16)
        self.assertNotIn("get_speeds", [c[0] for c in self.dev.calls])

        self.backend.set_torque([1.0] * 16)
        name, sent = self.dev.calls[-1]
        self.assertEqual(name, "set_current_limits")
        self.assertEqual(sent, [255] * 16)
        self.assertEqual(self.backend.get_torque(), [1.0] * 16)

    def test_read_faults_returns_code_tuples(self):
        self.dev.faults = [() for _ in range(16)]
        self.dev.faults[15] = ("motor_rotor_lock",)
        faults = self.backend.read_faults()
        self.assertEqual(len(faults), 16)
        self.assertEqual(faults[15], ("motor_rotor_lock",))
        self.dev.faults = [() for _ in range(15)]
        with self.assertRaises(ValueError):
            self.backend.read_faults()

    def test_device_info_and_close(self):
        self.assertIn("L20/left", self.backend.device_info())
        self.assertIn("1.0.10", self.backend.device_info())
        self.backend.close()
        self.assertTrue(self.dev.closed)


class CanIfaceTest(unittest.TestCase):
    def test_invalid_interface_names_rejected(self):
        for bad in ("", "can0/../x", "a" * 16, "can 0", "can0;rm"):
            with self.assertRaises(ValueError):
                can_iface.is_up(bad)
            with self.assertRaises(ValueError):
                can_iface.ensure_can_up(bad)

    def test_run_times_out_cleanly(self):
        with mock.patch.object(
            can_iface.subprocess, "run",
            side_effect=subprocess.TimeoutExpired("ip", can_iface._IP_TIMEOUT_S),
        ):
            rc, out = can_iface._run(["/usr/sbin/ip", "link"])
        self.assertNotEqual(rc, 0)
        self.assertIn("timed out", out)

    def test_already_up_wrong_bitrate_raises(self):
        with mock.patch.object(can_iface, "is_up", return_value=True), \
                mock.patch.object(can_iface, "_current_bitrate", return_value=500_000):
            with self.assertRaises(RuntimeError) as ctx:
                can_iface.ensure_can_up("can0", 1_000_000)
        self.assertIn("500000", str(ctx.exception))
        with mock.patch.object(can_iface, "is_up", return_value=True), \
                mock.patch.object(can_iface, "_current_bitrate", return_value=1_000_000):
            can_iface.ensure_can_up("can0", 1_000_000)


# ── config resolution ─────────────────────────────────────────────────────────
class ConfigTest(unittest.TestCase):
    def setUp(self):
        patcher = mock.patch.dict(os.environ, {}, clear=True)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_defaults(self):
        conf = hand_main.resolve_config({})
        self.assertEqual(conf["side"], "right")
        self.assertEqual(conf["can_iface"], "can0")
        self.assertEqual(conf["baudrate"], 1_000_000)
        self.assertEqual(conf["publish_rate_hz"], 10.0)
        self.assertIsNone(conf["speed"])
        self.assertIsNone(conf["torque"])

    def test_publish_rate_hz(self):
        self.assertEqual(hand_main.resolve_config({"publish_rate_hz": 5})["publish_rate_hz"], 5.0)
        self.assertEqual(hand_main.resolve_config({"publish_rate_hz": 0.1})["publish_rate_hz"], 0.1)
        for bad in (0, -1, 0.05, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                hand_main.resolve_config({"publish_rate_hz": bad})

    def test_env_fallbacks(self):
        with mock.patch.dict(
            os.environ,
            {"L20_HAND_SIDE": "left", "L20_HAND_CAN": "can1"},
        ):
            conf = hand_main.resolve_config({})
        self.assertEqual(conf["side"], "left")
        self.assertEqual(conf["can_iface"], "can1")

    def test_config_overrides_env(self):
        with mock.patch.dict(os.environ, {"L20_HAND_SIDE": "left"}):
            conf = hand_main.resolve_config({"side": "right"})
        self.assertEqual(conf["side"], "right")

    def test_invalid_side_and_baudrate_raise(self):
        with self.assertRaises(ValueError):
            hand_main.resolve_config({"side": "middle"})
        with self.assertRaises(ValueError):
            hand_main.resolve_config({"baudrate": 500_000})
        # a falsy-but-explicit baudrate must not silently fall back to 1 Mbps
        with self.assertRaises(ValueError):
            hand_main.resolve_config({"baudrate": 0})

    def test_limit_normalization(self):
        conf = hand_main.resolve_config({"speed": [255] * 16, "torque": [0.5] * 16})
        self.assertEqual(conf["speed"], [1.0] * 16)
        self.assertEqual(conf["torque"], [0.5] * 16)
        with self.assertRaises(ValueError):
            hand_main.resolve_config({"speed": [0.5] * 6})
        with self.assertRaises(ValueError):
            hand_main.resolve_config({"speed": [-0.1] * 16})


# ── gRPC handlers ─────────────────────────────────────────────────────────────
class FakeBackend:
    def __init__(self, positions=None):
        self.positions = list(positions if positions is not None else [0.5] * 16)
        self.speed = [0.5] * 16
        self.torque = [0.5] * 16
        self.faults = [() for _ in range(16)]
        self.set_pos_calls = []
        self.set_speed_calls = []
        self.set_torque_calls = []
        self.read_pos_calls = 0
        self.read_hook = None
        self.raise_on_read = None
        self.raise_on_set = None
        self.closed = False

    def read_joint_pos(self, timeout=0.5):
        _ = timeout
        self.read_pos_calls += 1
        if self.raise_on_read is not None:
            raise self.raise_on_read
        if self.read_hook is not None:
            self.read_hook(self.read_pos_calls)
        return list(self.positions)

    def set_joint_pos(self, positions):
        if self.raise_on_set is not None:
            raise self.raise_on_set
        self.set_pos_calls.append(list(positions))
        self.positions = list(positions)

    def read_faults(self, timeout=0.5):
        _ = timeout
        return [tuple(c) for c in self.faults]

    def get_speed(self, timeout=0.5):
        _ = timeout
        return list(self.speed)

    def set_speed(self, speed):
        if self.raise_on_set is not None:
            raise self.raise_on_set
        self.set_speed_calls.append(list(speed))
        self.speed = list(speed)

    def get_torque(self, timeout=0.5):
        _ = timeout
        return list(self.torque)

    def set_torque(self, torque):
        if self.raise_on_set is not None:
            raise self.raise_on_set
        self.set_torque_calls.append(list(torque))
        self.torque = list(torque)

    def device_info(self):
        return "L20/left"

    def close(self):
        self.closed = True


class HandlerTest(unittest.TestCase):
    def setUp(self):
        hand_main._stop_polling()
        self._saved_hand = hand_main._hand
        self._saved_targets = list(hand_main._targets)
        self._saved_window = hand_main._MOTION_WINDOW_S
        self._saved_rate = hand_main._publish_rate_hz
        self._saved_state = hand_main._state
        hand_main._hand = None
        hand_main._targets[:] = [0.0] * 16
        hand_main._MOTION_WINDOW_S = 0.0
        hand_main._publish_rate_hz = hand_main._DEFAULT_PUBLISH_RATE_HZ
        hand_main._state = hand_main.StateCache()

    def tearDown(self):
        hand_main._stop_polling()
        hand_main._MOTION_WINDOW_S = self._saved_window
        hand_main._publish_rate_hz = self._saved_rate
        hand_main._state = self._saved_state
        hand_main._hand = self._saved_hand
        hand_main._targets[:] = self._saved_targets

    def test_info_ok_and_uninitialized(self):
        resp = hand_main.info(hand_pb2.GetHandInfo_Request(), None)
        self.assertFalse(resp.ok)
        hand_main._hand = FakeBackend()
        resp = hand_main.info(hand_pb2.GetHandInfo_Request(), None)
        self.assertTrue(resp.ok)
        self.assertEqual([j.name for j in resp.joints], AXIS_NAMES)
        self.assertEqual(len(resp.joints), 16)
        self.assertEqual(resp.joints[0].finger, "thumb")
        self.assertEqual(resp.joints[0].type, "oppose")
        self.assertEqual(resp.joints[5].type, "bend")

    def test_all_handlers_reject_uninitialized(self):
        cases = [
            (hand_main.info, hand_pb2.GetHandInfo_Request()),
            (hand_main.move_joint, hand_pb2.MoveJoint_Request()),
            (hand_main.move_finger, hand_pb2.MoveFinger_Request()),
            (hand_main.get_state, hand_pb2.GetHandState_Request()),
            (hand_main.set_joint_speed_limits, hand_pb2.SetJointSpeedLimits_Request()),
            (hand_main.set_joint_torque_limits, hand_pb2.SetJointTorqueLimits_Request()),
            (hand_main.set_finger_speed_limits, hand_pb2.SetFingerSpeedLimits_Request()),
            (hand_main.set_finger_torque_limits, hand_pb2.SetFingerTorqueLimits_Request()),
        ]
        for fn, req in cases:
            resp = fn(req, None)
            self.assertFalse(resp.ok, fn.__name__)
            self.assertIn("not initialized", resp.message, fn.__name__)

    def test_move_joint_overlays_and_holds_other_axes(self):
        fake = FakeBackend()
        hand_main._hand = fake
        hand_main._targets[:] = [0.3] * 16
        resp = hand_main.move_joint(
            hand_pb2.MoveJoint_Request(
                targets=[hand_pb2.JointValue(name="index_root", value=0.4)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        self.assertEqual(len(fake.set_pos_calls), 1)
        sent = fake.set_pos_calls[0]
        self.assertEqual(len(sent), 16)
        self.assertAlmostEqual(sent[5], 0.4)
        for i in (0, 4, 6, 15):
            self.assertAlmostEqual(sent[i], 0.3)
        self.assertAlmostEqual(hand_main._targets[5], 0.4)
        self.assertAlmostEqual(hand_main._targets[0], 0.3)

    def test_move_joint_rejects_invalid_requests(self):
        fake = FakeBackend()
        hand_main._hand = fake
        bad = [
            [],
            [hand_pb2.JointValue(name="no_such_axis", value=0.25)],
            [
                hand_pb2.JointValue(name="index_root", value=0.25),
                hand_pb2.JointValue(name="index_root", value=0.5),
            ],
            [hand_pb2.JointValue(name="index_root", value=1.5)],
            [hand_pb2.JointValue(name="index_root", value=float("nan"))],
        ]
        for targets in bad:
            resp = hand_main.move_joint(hand_pb2.MoveJoint_Request(targets=targets), None)
            self.assertFalse(resp.ok)
            self.assertTrue(resp.message)
        self.assertEqual(fake.set_pos_calls, [])

    def test_move_joint_reports_backend_error(self):
        fake = FakeBackend()
        fake.raise_on_set = RuntimeError("bus offline")
        hand_main._hand = fake
        resp = hand_main.move_joint(
            hand_pb2.MoveJoint_Request(
                targets=[hand_pb2.JointValue(name="index_root", value=0.4)]
            ),
            None,
        )
        self.assertFalse(resp.ok)
        self.assertIn("bus offline", resp.message)
        self.assertEqual(hand_main._targets, [0.0] * 16)

    def test_move_finger_expands_to_axis_group(self):
        fake = FakeBackend()
        hand_main._hand = fake
        hand_main._targets[:] = [0.1] * 16
        resp = hand_main.move_finger(
            hand_pb2.MoveFinger_Request(
                targets=[hand_pb2.FingerValue(finger="index", type="bend", value=0.5)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        sent = fake.set_pos_calls[0]
        self.assertAlmostEqual(sent[5], 0.5)
        self.assertAlmostEqual(sent[6], 0.5)
        self.assertAlmostEqual(sent[4], 0.1)
        self.assertAlmostEqual(sent[0], 0.1)

        resp = hand_main.move_finger(
            hand_pb2.MoveFinger_Request(
                targets=[
                    hand_pb2.FingerValue(finger="thumb", type="oppose", value=0.7),
                    hand_pb2.FingerValue(finger="thumb", type="bend", value=0.2),
                    hand_pb2.FingerValue(finger="ring", type="sway", value=0.3),
                ]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        sent = fake.set_pos_calls[1]
        self.assertAlmostEqual(sent[0], 0.7)
        self.assertAlmostEqual(sent[1], 0.1)
        self.assertAlmostEqual(sent[2], 0.2)
        self.assertAlmostEqual(sent[3], 0.2)
        self.assertAlmostEqual(sent[10], 0.3)
        self.assertAlmostEqual(sent[11], 0.1)

    def test_move_finger_rejects_invalid_requests(self):
        fake = FakeBackend()
        hand_main._hand = fake
        bad = [
            [],
            [hand_pb2.FingerValue(finger="", type="bend", value=0.5)],
            [hand_pb2.FingerValue(finger="palm", type="bend", value=0.5)],
            [hand_pb2.FingerValue(finger="middle", type="oppose", value=0.5)],
            [
                hand_pb2.FingerValue(finger="index", type="bend", value=0.2),
                hand_pb2.FingerValue(finger="index", type="bend", value=0.4),
            ],
            [hand_pb2.FingerValue(finger="index", type="bend", value=1.5)],
            [hand_pb2.FingerValue(finger="index", type="bend", value=float("inf"))],
        ]
        for targets in bad:
            resp = hand_main.move_finger(hand_pb2.MoveFinger_Request(targets=targets), None)
            self.assertFalse(resp.ok)
            self.assertTrue(resp.message)
        self.assertEqual(fake.set_pos_calls, [])

    def test_set_joint_speed_and_torque_limits_overlay(self):
        fake = FakeBackend()
        hand_main._hand = fake
        resp = hand_main.set_joint_speed_limits(
            hand_pb2.SetJointSpeedLimits_Request(
                limits=[hand_pb2.JointValue(name="pinky_tip", value=0.2)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        self.assertAlmostEqual(fake.set_speed_calls[0][15], 0.2)
        self.assertAlmostEqual(fake.set_speed_calls[0][0], 0.5)

        resp = hand_main.set_joint_torque_limits(
            hand_pb2.SetJointTorqueLimits_Request(
                limits=[hand_pb2.JointValue(name="thumb_rotation", value=0.9)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        self.assertAlmostEqual(fake.set_torque_calls[0][0], 0.9)
        self.assertAlmostEqual(fake.set_torque_calls[0][1], 0.5)

        resp = hand_main.set_joint_speed_limits(
            hand_pb2.SetJointSpeedLimits_Request(
                limits=[hand_pb2.JointValue(name="pinky_tip", value=2.0)]
            ),
            None,
        )
        self.assertFalse(resp.ok)
        self.assertEqual(len(fake.set_speed_calls), 1)

    def test_set_finger_limits_update_group_only(self):
        fake = FakeBackend()
        hand_main._hand = fake
        resp = hand_main.set_finger_speed_limits(
            hand_pb2.SetFingerSpeedLimits_Request(
                limits=[hand_pb2.FingerValue(finger="ring", type="bend", value=0.25)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        self.assertAlmostEqual(fake.set_speed_calls[0][11], 0.25)
        self.assertAlmostEqual(fake.set_speed_calls[0][12], 0.25)
        self.assertAlmostEqual(fake.set_speed_calls[0][10], 0.5)

        resp = hand_main.set_finger_torque_limits(
            hand_pb2.SetFingerTorqueLimits_Request(
                limits=[hand_pb2.FingerValue(finger="pinky", type="sway", value=0.75)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        self.assertAlmostEqual(fake.set_torque_calls[0][13], 0.75)
        self.assertAlmostEqual(fake.set_torque_calls[0][14], 0.5)

        resp = hand_main.set_finger_torque_limits(
            hand_pb2.SetFingerTorqueLimits_Request(
                limits=[hand_pb2.FingerValue(finger="pinky", type="adjacent", value=0.5)]
            ),
            None,
        )
        self.assertFalse(resp.ok)
        self.assertEqual(len(fake.set_torque_calls), 1)

    def test_get_state_static_and_faults(self):
        fake = FakeBackend(positions=[0.25] * 16)
        fake.faults[15] = ("motor_rotor_lock",)
        hand_main._hand = fake
        resp = hand_main.get_state(hand_pb2.GetHandState_Request(), None)
        self.assertTrue(resp.ok, resp.message)
        self.assertEqual([j.name for j in resp.state.joints], AXIS_NAMES)
        self.assertAlmostEqual(resp.state.joints[3].value, 0.25)
        self.assertFalse(resp.moving)
        self.assertEqual(resp.faults, ["pinky_tip: motor_rotor_lock"])
        self.assertFalse(resp.contact_forces_valid)
        self.assertEqual(list(resp.contacts), [])
        self.assertGreater(resp.sampled_at_unix_s, 0)

    def test_get_state_detects_motion(self):
        fake = FakeBackend(positions=[0.2] * 16)

        def hook(n):
            if n == 2:
                fake.positions[0] = 0.9

        fake.read_hook = hook
        hand_main._hand = fake
        resp = hand_main.get_state(hand_pb2.GetHandState_Request(), None)
        self.assertTrue(resp.ok, resp.message)
        self.assertTrue(resp.moving)

    def test_get_state_read_failure_and_wrong_length(self):
        fake = FakeBackend()
        fake.raise_on_read = TimeoutError("no reply")
        hand_main._hand = fake
        resp = hand_main.get_state(hand_pb2.GetHandState_Request(), None)
        self.assertFalse(resp.ok)
        self.assertIn("no reply", resp.message)

        fake = FakeBackend(positions=[0.2] * 15)
        hand_main._hand = fake
        resp = hand_main.get_state(hand_pb2.GetHandState_Request(), None)
        self.assertFalse(resp.ok)

    def test_init_seeds_targets_read_only(self):
        fake = FakeBackend(positions=[0.4] * 16)
        with mock.patch.object(hand_main, "_open_backend", return_value=fake), \
                mock.patch.object(hand_main, "_start_polling"):
            result = hand_main.init({"side": "left"})
        self.assertIsInstance(result, Ok)
        self.assertEqual(fake.read_pos_calls, 1)
        self.assertEqual(fake.set_pos_calls, [])
        self.assertEqual(fake.set_speed_calls, [])
        self.assertEqual(fake.set_torque_calls, [])
        self.assertEqual(hand_main._targets, [0.4] * 16)

    def test_init_applies_configured_limits(self):
        fake = FakeBackend()
        with mock.patch.object(hand_main, "_open_backend", return_value=fake), \
                mock.patch.object(hand_main, "_start_polling"):
            result = hand_main.init(
                {"side": "left", "speed": [255] * 16, "torque": [0.3] * 16}
            )
        self.assertIsInstance(result, Ok)
        self.assertEqual(fake.set_speed_calls, [[1.0] * 16])
        self.assertEqual(fake.set_torque_calls, [[0.3] * 16])

    def test_init_failure_closes_backend(self):
        fake = FakeBackend()
        fake.raise_on_read = RuntimeError("iface down")
        with mock.patch.object(hand_main, "_open_backend", return_value=fake):
            result = hand_main.init({"side": "left"})
        self.assertIsInstance(result, Err)
        self.assertTrue(fake.closed)
        self.assertIsNone(hand_main._hand)

        with mock.patch.object(
            hand_main, "_open_backend", side_effect=RuntimeError("no adapter")
        ):
            result = hand_main.init({"side": "left"})
        self.assertIsInstance(result, Err)
        self.assertIsNone(hand_main._hand)

    def test_shutdown_closes_without_motion(self):
        fake = FakeBackend()
        hand_main._hand = fake
        result = hand_main.shutdown()
        self.assertIsInstance(result, Ok)
        self.assertTrue(fake.closed)
        self.assertEqual(fake.set_pos_calls, [])
        self.assertIsNone(hand_main._hand)
        self.assertIsInstance(hand_main.shutdown(), Ok)

    def test_state_cache_latest_and_wait_next(self):
        cache = hand_main.StateCache()
        seq, values = cache.latest(timeout=0.01)
        self.assertEqual(seq, 0)
        self.assertIsNone(values)
        cache.publish([0.1] * 16)
        seq, values = cache.latest(timeout=0.01)
        self.assertEqual(seq, 1)
        self.assertAlmostEqual(values[0], 0.1)
        # wait_next returns immediately when a newer snapshot exists.
        seq2, values2 = cache.wait_next(seq, timeout=0.01)
        self.assertEqual(seq2, seq)
        self.assertEqual(values2, values)
        # a timed-out wait returns the same sequence, not a new one.
        seq3, _ = cache.wait_next(seq2, timeout=0.01)
        self.assertEqual(seq3, seq2)
        cache.publish([0.9] * 16)
        seq4, values4 = cache.wait_next(seq2, timeout=0.1)
        self.assertEqual(seq4, seq2 + 1)
        self.assertAlmostEqual(values4[0], 0.9)

    def test_wake_unblocks_wait_next_without_new_snapshot(self):
        cache = hand_main.StateCache()
        cache.publish([0.2] * 16)
        seq, _ = cache.latest(timeout=0.01)
        out = {}
        worker = threading.Thread(
            target=lambda: out.setdefault("result", cache.wait_next(seq, timeout=5.0))
        )
        worker.start()
        time.sleep(0.1)  # let the worker block in wait_next
        started = time.monotonic()
        cache.wake()
        worker.join(1.0)
        self.assertFalse(worker.is_alive())
        self.assertLess(time.monotonic() - started, 0.5)
        out_seq, _ = out["result"]
        self.assertEqual(out_seq, seq)

    def test_streams_return_nothing_uninitialized(self):
        self.assertEqual(list(hand_main.state_joint(hand_pb2.JointState(), None)), [])
        self.assertEqual(list(hand_main.state_finger(hand_pb2.FingerState(), None)), [])

    def test_state_joint_stream_yields_cached_snapshot(self):
        class _Ctx:
            def __init__(self):
                self.active = True

            def is_active(self):
                active, self.active = self.active, False
                return active

        hand_main._hand = FakeBackend()
        values = [i / 15.0 for i in range(16)]
        hand_main._state.publish(values)
        msgs = list(hand_main.state_joint(hand_pb2.JointState(), _Ctx()))
        self.assertEqual(len(msgs), 1)
        self.assertEqual([j.name for j in msgs[0].joints], AXIS_NAMES)
        for got, want in zip(msgs[0].joints, values):
            self.assertAlmostEqual(got.value, want)

        msgs = list(hand_main.state_finger(hand_pb2.FingerState(), _Ctx()))
        self.assertEqual(len(msgs), 1)
        by_key = {(f.finger, f.type): f.value for f in msgs[0].fingers}
        self.assertAlmostEqual(by_key[("thumb", "oppose")], values[0])
        self.assertAlmostEqual(by_key[("thumb", "other")], values[1])
        self.assertAlmostEqual(by_key[("thumb", "bend")], (values[2] + values[3]) / 2)
        self.assertAlmostEqual(by_key[("index", "sway")], values[4])
        self.assertAlmostEqual(by_key[("index", "bend")], (values[5] + values[6]) / 2)
        self.assertAlmostEqual(by_key[("pinky", "bend")], (values[14] + values[15]) / 2)
        self.assertEqual(len(by_key), 11)

    def test_init_publishes_hand_only_after_startup(self):
        fake = FakeBackend(positions=[0.4] * 16)
        seen = []
        orig_read = fake.read_joint_pos
        orig_speed = fake.set_speed
        orig_torque = fake.set_torque

        def read(*a, **kw):
            seen.append(("read", hand_main._hand))
            return orig_read(*a, **kw)

        def speed(*a, **kw):
            seen.append(("speed", hand_main._hand))
            return orig_speed(*a, **kw)

        def torque(*a, **kw):
            seen.append(("torque", hand_main._hand))
            return orig_torque(*a, **kw)

        fake.read_joint_pos = read
        fake.set_speed = speed
        fake.set_torque = torque
        with mock.patch.object(hand_main, "_open_backend", return_value=fake), \
                mock.patch.object(hand_main, "_start_polling"):
            result = hand_main.init(
                {"side": "right", "speed": [0.2] * 16, "torque": [0.3] * 16}
            )
        self.assertIsInstance(result, Ok)
        self.assertEqual([step for step, _ in seen], ["read", "speed", "torque"])
        self.assertTrue(all(h is None for _, h in seen))
        self.assertIs(hand_main._hand, fake)
        self.assertEqual(hand_main._targets, [0.4] * 16)
        hand_main.shutdown()

    def test_shutdown_wakes_active_streams(self):
        class _Ctx:
            def is_active(self):
                return True

        fake = FakeBackend()
        hand_main._hand = fake
        hand_main._state.publish([0.2] * 16)
        for gen in (
            hand_main.state_joint(hand_pb2.JointState(), _Ctx()),
            hand_main.state_finger(hand_pb2.FingerState(), _Ctx()),
        ):
            self.assertIsNotNone(next(gen))
            self.assertIsInstance(hand_main.shutdown(), Ok)
            self.assertEqual(list(gen), [])
            hand_main._hand = fake

    def test_get_state_motion_window_allows_concurrent_move(self):
        fake = FakeBackend(positions=[0.2] * 16)
        first_read = threading.Event()

        def hook(n):
            if n == 1:
                first_read.set()

        fake.read_hook = hook
        hand_main._hand = fake
        hand_main._MOTION_WINDOW_S = 0.2
        out = {}
        worker = threading.Thread(
            target=lambda: out.setdefault(
                "resp", hand_main.get_state(hand_pb2.GetHandState_Request(), None)
            )
        )
        worker.start()
        self.assertTrue(first_read.wait(1.0))
        resp = hand_main.move_joint(
            hand_pb2.MoveJoint_Request(
                targets=[hand_pb2.JointValue(name="index_root", value=0.9)]
            ),
            None,
        )
        self.assertTrue(resp.ok, resp.message)
        worker.join(2.0)
        self.assertFalse(worker.is_alive())
        self.assertTrue(out["resp"].ok, out["resp"].message)
        self.assertTrue(out["resp"].moving)

    def test_shutdown_during_get_state_window_fails_cleanly(self):
        fake = FakeBackend(positions=[0.2] * 16)
        first_read = threading.Event()

        def hook(n):
            if n == 1:
                first_read.set()

        fake.read_hook = hook
        hand_main._hand = fake
        hand_main._MOTION_WINDOW_S = 0.2
        out = {}
        worker = threading.Thread(
            target=lambda: out.setdefault(
                "resp", hand_main.get_state(hand_pb2.GetHandState_Request(), None)
            )
        )
        worker.start()
        self.assertTrue(first_read.wait(1.0))
        self.assertIsInstance(hand_main.shutdown(), Ok)
        worker.join(2.0)
        self.assertFalse(worker.is_alive())
        self.assertFalse(out["resp"].ok)
        self.assertIn("hand changed", out["resp"].message)

    def test_init_starts_and_shutdown_stops_polling(self):
        fake = FakeBackend(positions=[0.3] * 16)
        with mock.patch.object(hand_main, "_open_backend", return_value=fake):
            result = hand_main.init({"side": "left", "publish_rate_hz": 100.0})
        self.assertIsInstance(result, Ok)
        self.assertIsNotNone(hand_main._poll_thread)
        seq, values = hand_main._state.wait_next(-1, timeout=1.0)
        self.assertGreaterEqual(seq, 1)
        self.assertAlmostEqual(values[0], 0.3)
        result = hand_main.shutdown()
        self.assertIsInstance(result, Ok)
        self.assertIsNone(hand_main._poll_thread)
        self.assertTrue(fake.closed)

    def test_poll_errors_do_not_kill_stream(self):
        fake = FakeBackend(positions=[0.3] * 16)
        fake.raise_on_read = RuntimeError("transient")
        hand_main._start_polling(fake, 100.0)
        try:
            import time

            time.sleep(0.05)
            self.assertTrue(hand_main._poll_thread.is_alive())
            hand_main._state.publish([0.6] * 16)
            _, values = hand_main._state.latest(timeout=0.1)
            self.assertAlmostEqual(values[0], 0.6)
        finally:
            hand_main._stop_polling()
        self.assertIsNone(hand_main._poll_thread)


if __name__ == "__main__":
    unittest.main()
