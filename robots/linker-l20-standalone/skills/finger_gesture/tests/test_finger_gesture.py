# SPDX-License-Identifier: MulanPSL-2.0
"""No-hardware tests for the finger_gesture skill.

The primitive is replaced by tiny fakes; nothing opens a bus or moves a hand.
"""
from __future__ import annotations

import math
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

_PKG = Path(__file__).resolve().parents[1]
if str(_PKG) not in sys.path:
    sys.path.insert(0, str(_PKG))

from finger_gesture import poses  # noqa: E402
from finger_gesture.primitive_clients import PrimitiveHand  # noqa: E402

# The 16 (finger, type) groups hand/info reports for the LinkerHand L20 layout:
# the required bend/oppose groups plus sway and other extras.
_L20_PAIRS = [
    ("thumb", "oppose"),
    ("thumb", "other"),
    ("thumb", "bend"),
    ("index", "sway"),
    ("index", "bend"),
    ("middle", "sway"),
    ("middle", "bend"),
    ("ring", "sway"),
    ("ring", "bend"),
    ("pinky", "sway"),
    ("pinky", "bend"),
]


class GestureTableTest(unittest.TestCase):
    def test_all_poses_cover_required_pairs_and_are_conservative(self):
        for name, pose in poses.POSES.items():
            poses.validate_pose(pose)
            self.assertEqual(set(pose), set(poses.REQUIRED_PAIRS), name)
            self.assertEqual(pose[poses.THUMB_OPPOSE], 0.0, name)
            for pair, value in pose.items():
                self.assertGreaterEqual(value, 0.0, (name, pair))
                self.assertLessEqual(value, 0.8, (name, pair))

    def test_open_is_all_zero(self):
        for pair, value in poses.pose_vector("open").items():
            self.assertEqual(value, 0.0, pair)

    def test_resolve_aliases(self):
        self.assertEqual(poses.resolve_gesture("paper"), "open")
        self.assertEqual(poses.resolve_gesture("five"), "open")
        self.assertEqual(poses.resolve_gesture(" Rock "), "fist")
        self.assertEqual(poses.resolve_gesture("SCISSORS"), "peace")
        self.assertEqual(poses.resolve_gesture("thumb-up"), "thumbs_up")
        self.assertEqual(poses.resolve_gesture("half_grip"), "claw")

    def test_resolve_unknown_rejected(self):
        with self.assertRaises(ValueError):
            poses.resolve_gesture("wave")

    def test_count_sequence_is_one_through_five(self):
        self.assertEqual(
            poses.COUNT_SEQUENCE, ("point", "peace", "three", "four", "open")
        )
        for gesture in poses.COUNT_SEQUENCE:
            poses.validate_pose(poses.pose_vector(gesture))
        four = poses.POSES["four"]
        self.assertEqual(four[poses.THUMB_BEND], 0.8)
        for finger in ("index", "middle", "ring", "pinky"):
            self.assertEqual(four[(finger, "bend")], 0.0)
        self.assertTrue(
            all(value == 0.0 for value in poses.pose_vector("five").values())
        )

    def test_parse_hold_s(self):
        self.assertEqual(poses.parse_hold_s(""), 2.0)
        self.assertEqual(poses.parse_hold_s(None), 2.0)
        self.assertEqual(poses.parse_hold_s("0.5"), 0.5)
        self.assertEqual(poses.parse_hold_s("99"), 10.0)
        for bad in ("x", "0", "-1", "nan", "inf"):
            with self.assertRaises(ValueError, msg=bad):
                poses.parse_hold_s(bad)


class LayoutValidationTest(unittest.TestCase):
    def test_l20_layout_accepted(self):
        have = poses.validate_layout(_L20_PAIRS)
        self.assertEqual(len(have), len(set(_L20_PAIRS)))

    def test_missing_required_group_rejected_with_names(self):
        pairs = [p for p in _L20_PAIRS if p != ("pinky", "bend")]
        with self.assertRaises(ValueError) as ctx:
            poses.validate_layout(pairs)
        self.assertIn("pinky", str(ctx.exception))
        self.assertIn("bend", str(ctx.exception))

    def test_three_finger_hand_rejected(self):
        with self.assertRaises(ValueError):
            poses.validate_layout(
                [
                    ("thumb", "oppose"),
                    ("thumb", "bend"),
                    ("index", "bend"),
                    ("middle", "bend"),
                ]
            )

    def test_non_finger_axes_ignored(self):
        have = poses.validate_layout(list(_L20_PAIRS) + [("", "other")])
        self.assertEqual(have, frozenset(_L20_PAIRS))

    def test_validate_pose_rejects_bad_values(self):
        pose = poses.pose_vector("fist")
        bad = dict(pose)
        bad[("index", "bend")] = 1.2
        with self.assertRaises(ValueError):
            poses.validate_pose(bad)
        bad = dict(pose)
        bad[("index", "bend")] = math.nan
        with self.assertRaises(ValueError):
            poses.validate_pose(bad)
        bad = dict(pose)
        del bad[("index", "bend")]
        with self.assertRaises(ValueError):
            poses.validate_pose(bad)


class _FakeMoveFinger:
    def __init__(self, ok: bool = True, message: str = ""):
        self.requests = []
        self._ok = ok
        self._message = message

    def MoveFinger(self, request, timeout=None):
        self.requests.append(request)
        return SimpleNamespace(ok=self._ok, message=self._message)


class _FakeValue:
    def __init__(self, finger, type, value):
        self.finger = finger
        self.type = type
        self.value = value


class _FakePb:
    FingerValue = _FakeValue

    class MoveFinger_Request:
        def __init__(self, targets):
            self.targets = targets


class PrimitiveHandTest(unittest.TestCase):
    def _hand(self, stub):
        return PrimitiveHand(
            move_finger_stub=stub,
            hand_pb2=_FakePb,
            pairs=_L20_PAIRS,
        )

    def test_set_pose_sends_required_groups_in_canonical_order(self):
        stub = _FakeMoveFinger()
        hand = self._hand(stub)
        self.assertEqual(hand.num_pairs, len(set(_L20_PAIRS)))
        hand.set_pose(poses.pose_vector("peace"))
        self.assertEqual(len(stub.requests), 1)
        sent = [(t.finger, t.type, t.value) for t in stub.requests[0].targets]
        expected = [(f, t, poses.POSES["peace"][(f, t)]) for f, t in poses.REQUIRED_PAIRS]
        self.assertEqual(sent, expected)
        # Never sends sway / other groups.
        for finger, typ, _ in sent:
            self.assertIn(typ, ("bend", "oppose"))
            self.assertNotEqual((finger, typ), ("wrist", "other"))

    def test_set_pose_rejects_local_invalid_pose_without_rpc(self):
        stub = _FakeMoveFinger()
        hand = self._hand(stub)
        pose = poses.pose_vector("open")
        pose[("index", "bend")] = -0.1
        with self.assertRaises(ValueError):
            hand.set_pose(pose)
        self.assertEqual(stub.requests, [])

    def test_set_pose_raises_on_primitive_rejection(self):
        stub = _FakeMoveFinger(ok=False, message="invalid value")
        hand = self._hand(stub)
        with self.assertRaises(RuntimeError) as ctx:
            hand.set_pose(poses.pose_vector("open"))
        self.assertIn("invalid value", str(ctx.exception))

    def test_open_hand_sends_all_zeros(self):
        stub = _FakeMoveFinger()
        hand = self._hand(stub)
        hand.open_hand()
        self.assertEqual(len(stub.requests), 1)
        self.assertTrue(all(t.value == 0.0 for t in stub.requests[0].targets))

    def test_bad_layout_rejected_in_constructor(self):
        with self.assertRaises(ValueError):
            PrimitiveHand(
                move_finger_stub=_FakeMoveFinger(),
                hand_pb2=_FakePb,
                pairs=[("thumb", "bend"), ("index", "bend")],
            )

    def test_close_closes_channels(self):
        closed = []

        class _Ch:
            def __init__(self):
                self.endpoint = "x"

            def close(self):
                closed.append(True)

        hand = PrimitiveHand(
            move_finger_stub=_FakeMoveFinger(),
            hand_pb2=_FakePb,
            pairs=_L20_PAIRS,
            channels=[_Ch(), _Ch()],
        )
        hand.close()
        self.assertEqual(len(closed), 2)


class _FakeHand:
    def __init__(self, fail_on_pose: bool = False, fail_on_open: bool = False):
        self.calls = []
        self._fail = fail_on_pose
        self._fail_open = fail_on_open

    def set_pose(self, pose):
        self.calls.append(("set_pose", pose))
        if self._fail:
            raise RuntimeError("boom")

    def open_hand(self):
        self.calls.append(("open_hand", None))
        if self._fail_open:
            raise RuntimeError("open boom")

    def close(self):
        self.calls.append(("close", None))


class ShowGestureHandlerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import finger_gesture.main as main_mod

        cls.main = main_mod
        cls.mcp = sys.modules["finger_gesture_mcp"]

    def setUp(self):
        self.main._state["hand"] = None
        self.main._state["cancel"].clear()

    def _call(self, gesture: str, hold_s: str = ""):
        req = self.mcp.ShowGesture_Request(gesture=gesture, hold_s=hold_s)
        return self.main.show_gesture(req)

    def test_not_activated_rejected(self):
        resp = self._call("fist")
        self.assertFalse(resp.ok)

    def test_bad_gesture_rejected(self):
        self.main._state["hand"] = _FakeHand()
        resp = self._call("wave")
        self.assertFalse(resp.ok)
        self.assertIn("wave", resp.message)

    def test_bad_hold_rejected(self):
        self.main._state["hand"] = _FakeHand()
        resp = self._call("fist", "0")
        self.assertFalse(resp.ok)

    def test_gesture_holds_then_opens(self):
        hand = _FakeHand()
        self.main._state["hand"] = hand
        with mock.patch.object(
            self.main._state["cancel"], "wait", return_value=False
        ) as wait:
            resp = self._call("peace", "1.5")
        self.assertTrue(resp.ok, resp.message)
        wait.assert_called_once_with(1.5)
        self.assertEqual([c[0] for c in hand.calls], ["set_pose", "open_hand"])
        self.assertEqual(hand.calls[0][1], poses.POSES["peace"])

    def test_hand_failure_still_opens_and_reports_error(self):
        hand = _FakeHand(fail_on_pose=True)
        self.main._state["hand"] = hand
        with mock.patch.object(self.main._state["cancel"], "wait", return_value=False):
            resp = self._call("fist")
        self.assertFalse(resp.ok)
        self.assertEqual([c[0] for c in hand.calls], ["set_pose", "open_hand"])

    def test_open_failure_does_not_mask_pose_error(self):
        hand = _FakeHand(fail_on_pose=True, fail_on_open=True)
        self.main._state["hand"] = hand
        with mock.patch.object(self.main._state["cancel"], "wait", return_value=False):
            resp = self._call("fist")
        self.assertFalse(resp.ok)
        self.assertIn("boom", resp.message)
        self.assertNotIn("open boom", resp.message)

    def test_deactivate_opens_and_drops_handle(self):
        hand = _FakeHand()
        self.main._state["hand"] = hand
        self.main.deactivate()
        self.assertEqual([c[0] for c in hand.calls], ["open_hand", "close"])
        self.assertIsNone(self.main._state["hand"])
        self.assertTrue(self.main._state["cancel"].is_set())

    def test_deactivate_interrupts_inflight_gesture(self):
        hand = _FakeHand()
        started = threading.Event()
        orig_set_pose = hand.set_pose

        def set_pose(pose):
            orig_set_pose(pose)
            started.set()

        hand.set_pose = set_pose
        self.main._state["hand"] = hand
        out = {}
        worker = threading.Thread(
            target=lambda: out.setdefault("resp", self._call("fist", "10"))
        )
        worker.start()
        self.assertTrue(started.wait(1.0))
        deactivator = threading.Thread(target=self.main.deactivate)
        deactivator.start()
        deactivator.join(2.0)
        worker.join(2.0)
        self.assertFalse(deactivator.is_alive())
        self.assertFalse(worker.is_alive())
        self.assertFalse(out["resp"].ok)
        self.assertIn("cancelled", out["resp"].message)
        names = [c[0] for c in hand.calls]
        self.assertEqual(names, ["set_pose", "open_hand", "open_hand", "close"])
        self.assertIsNone(self.main._state["hand"])

    def test_shutdown_does_not_move(self):
        hand = _FakeHand()
        self.main._state["hand"] = hand
        self.main.shutdown()
        self.assertEqual([c[0] for c in hand.calls], ["close"])
        self.assertTrue(self.main._state["cancel"].is_set())

    def test_connect_primitives_discovers_and_validates(self):
        from finger_gesture import primitive_clients

        class _InfoStub:
            def GetHandInfo(self, request, timeout=None):
                return SimpleNamespace(
                    ok=True,
                    joints=[SimpleNamespace(finger=f, type=t) for f, t in _L20_PAIRS],
                )

        move_stub = _FakeMoveFinger()
        channel = mock.Mock()
        skill = SimpleNamespace(
            connect_capability=mock.Mock(
                return_value=SimpleNamespace(endpoint="127.0.0.1:1")
            )
        )
        with mock.patch(
            "robonix_api.ATLAS.find_capability", return_value=[SimpleNamespace()]
        ) as find, mock.patch(
            "grpc.insecure_channel", return_value=channel
        ), mock.patch(
            "robonix_contracts_pb2_grpc.RobonixPrimitiveHandInfoStub",
            return_value=_InfoStub(),
        ), mock.patch(
            "robonix_contracts_pb2_grpc.RobonixPrimitiveHandMoveFingerStub",
            return_value=move_stub,
        ):
            hand = primitive_clients.connect_primitives(skill)
        self.assertEqual(find.call_count, 2)
        self.assertEqual(hand.num_pairs, len(set(_L20_PAIRS)))
        hand.set_pose(poses.pose_vector("fist"))
        self.assertEqual(len(move_stub.requests), 1)
        hand.close()
        self.assertEqual(channel.close.call_count, 2)

    def test_connect_primitives_cleans_up_on_bad_info(self):
        from finger_gesture import primitive_clients

        class _InfoStub:
            def GetHandInfo(self, request, timeout=None):
                return SimpleNamespace(ok=False, message="driver not init")

        channel = mock.Mock()
        skill = SimpleNamespace(
            connect_capability=mock.Mock(
                return_value=SimpleNamespace(endpoint="127.0.0.1:1")
            )
        )
        with mock.patch(
            "robonix_api.ATLAS.find_capability", return_value=[SimpleNamespace()]
        ), mock.patch(
            "grpc.insecure_channel", return_value=channel
        ), mock.patch(
            "robonix_contracts_pb2_grpc.RobonixPrimitiveHandInfoStub",
            return_value=_InfoStub(),
        ):
            with self.assertRaises(RuntimeError) as ctx:
                primitive_clients.connect_primitives(skill)
        self.assertIn("driver not init", str(ctx.exception))
        channel.close.assert_called_once()


class CountToFiveHandlerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import finger_gesture.main as main_mod

        cls.main = main_mod
        cls.mcp = sys.modules["finger_gesture_mcp"]

    def setUp(self):
        self.main._state["hand"] = None
        self.main._state["cancel"].clear()

    def _call(self, hold_s: str = ""):
        req = self.mcp.CountToFive_Request(hold_s=hold_s)
        return self.main.count_to_five(req)

    def test_not_activated_rejected(self):
        resp = self._call()
        self.assertFalse(resp.ok)

    def test_bad_hold_rejected(self):
        self.main._state["hand"] = _FakeHand()
        resp = self._call("0")
        self.assertFalse(resp.ok)

    def test_sequence_sets_pose_opens_to_reset_then_next(self):
        hand = _FakeHand()
        self.main._state["hand"] = hand
        with mock.patch.object(
            self.main._state["cancel"], "wait", return_value=False
        ) as wait:
            resp = self._call("0.5")
        self.assertTrue(resp.ok, resp.message)
        expected_calls = []
        for gesture in poses.COUNT_SEQUENCE:
            expected_calls.append(("set_pose", poses.POSES[gesture]))
            expected_calls.append(("open_hand", None))
        self.assertEqual(hand.calls, expected_calls)
        self.assertEqual([c.args for c in wait.call_args_list], [(0.5,)] * 5)

    def test_failure_mid_sequence_reopens_and_reports_progress(self):
        class _FailAtThird(_FakeHand):
            def __init__(self):
                super().__init__()
                self._poses = 0

            def set_pose(self, pose):
                self._poses += 1
                if self._poses == 3:
                    self.calls.append(("set_pose", pose))
                    raise RuntimeError("boom")
                super().set_pose(pose)

        hand = _FailAtThird()
        self.main._state["hand"] = hand
        with mock.patch.object(self.main._state["cancel"], "wait", return_value=False):
            resp = self._call("0.1")
        self.assertFalse(resp.ok)
        self.assertIn("2/5", resp.message)
        self.assertEqual(hand.calls[-1], ("open_hand", None))
        self.assertEqual(
            [c[0] for c in hand.calls],
            [
                "set_pose",
                "open_hand",
                "set_pose",
                "open_hand",
                "set_pose",
                "open_hand",
            ],
        )

    def test_deactivate_cancels_count_mid_sequence(self):
        hand = _FakeHand()
        started = threading.Event()
        orig_set_pose = hand.set_pose

        def set_pose(pose):
            orig_set_pose(pose)
            started.set()

        hand.set_pose = set_pose
        self.main._state["hand"] = hand
        out = {}
        worker = threading.Thread(
            target=lambda: out.setdefault("resp", self._call("10"))
        )
        worker.start()
        self.assertTrue(started.wait(1.0))
        deactivator = threading.Thread(target=self.main.deactivate)
        deactivator.start()
        deactivator.join(2.0)
        worker.join(2.0)
        self.assertFalse(worker.is_alive())
        self.assertFalse(out["resp"].ok)
        self.assertIn("cancelled", out["resp"].message)
        self.assertIn("0/5", out["resp"].message)


if __name__ == "__main__":
    unittest.main()
