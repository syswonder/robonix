import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from rbnx_pick.tasks import OutcomeUnknown, PickTasks


class HoldVerificationTests(unittest.TestCase):
    def task(self):
        task = PickTasks.__new__(PickTasks)
        task.active_profile = {}
        task.tool = Mock()
        task.tool.holding.return_value = True
        task._tool_state = Mock()
        return task

    def test_waits_briefly_for_fresh_feedback_after_motion(self):
        task = self.task()
        task._tool_state.side_effect = [
            ValueError("STALE_FEEDBACK: end effector feedback is stale"),
            {"holding": True},
        ]
        with patch("rbnx_pick.tasks.time.sleep"):
            state = task._verify_hold()
        self.assertEqual(state, {"holding": True})
        self.assertEqual(task._tool_state.call_count, 2)

    def test_persistent_stale_feedback_still_fails(self):
        task = self.task()
        task._tool_state.side_effect = ValueError(
            "STALE_FEEDBACK: end effector feedback is stale"
        )
        with patch("rbnx_pick.tasks.time.sleep"), \
                patch("rbnx_pick.tasks.time.monotonic", side_effect=[0.0, 6.0]):
            with self.assertRaisesRegex(ValueError, "STALE_FEEDBACK"):
                task._verify_hold()

    def test_holding_motion_verifies_before_and_after_only(self):
        task = PickTasks.__new__(PickTasks)
        task._stage = Mock()
        task._check_cancel = Mock()
        task._update = Mock()
        task._verify_hold = Mock()
        task.lock = threading.RLock()
        task.workcell = SimpleNamespace(timeout=10)
        task.plan_id = "plan"
        task.segment_index = 0
        task.tool_revision = "revision"
        task.plan_box = []
        statuses = iter([
            {"state": "RUNNING"},
            {"state": "SUCCEEDED", "pose": {"frame_id": "base"}},
        ])
        task.client = Mock()
        task.client.exchange.side_effect = lambda group, method, payload: (
            {"operation_id": "motion-1"}
            if method == "move_to_pose"
            else next(statuses)
        )
        with patch("rbnx_pick.tasks.time.sleep"):
            pose = task._move({}, "RETREAT", {"frame_id": "base"}, 0.2, holding=True)
        self.assertEqual(pose, {"frame_id": "base"})
        self.assertEqual(task._verify_hold.call_count, 2)

    def action_task(self):
        task = PickTasks.__new__(PickTasks)
        task.active_profile = {}
        task._stage = Mock()
        task._check_cancel = Mock()
        task.lock = threading.RLock()
        task.carrying = None
        task.tool = Mock()
        task.tool.kind = "gripper"
        task.tool.command = Mock()
        task.tool.settled.return_value = True
        task._tool_state = Mock()
        return task

    def test_tool_action_tolerates_initial_stale_feedback(self):
        task = self.action_task()
        stamps = (101.0, 101.12, 101.24)
        task._tool_state.side_effect = [
            ValueError("STALE_FEEDBACK: end effector feedback is stale"),
            ValueError("STALE_FEEDBACK: end effector feedback is stale"),
            *({"sampled_at_unix_s": stamp, "moving": False} for stamp in stamps),
        ]
        with patch("rbnx_pick.tasks.time.time", return_value=100.0), \
                patch("rbnx_pick.tasks.time.monotonic", return_value=0.0), \
                patch("rbnx_pick.tasks.time.sleep"):
            result = task._tool_action_once(
                {}, "CLOSE", holding=True, timeout=15.0, action={}
            )
        self.assertEqual(result["holding"], True)
        self.assertEqual(result["source"], "gripper_feedback")
        self.assertEqual(result["sampled_at_unix_s"], 101.24)
        self.assertEqual(task._tool_state.call_count, 5)

    def test_tool_action_persistent_stale_feedback_raises_outcome_unknown(self):
        task = self.action_task()
        task._tool_state.side_effect = ValueError(
            "STALE_FEEDBACK: end effector feedback is stale"
        )
        now = [0.0]
        with patch("rbnx_pick.tasks.time.time", return_value=100.0), \
                patch("rbnx_pick.tasks.time.monotonic",
                      side_effect=lambda: now[0]), \
                patch("rbnx_pick.tasks.time.sleep",
                      side_effect=lambda seconds: now.__setitem__(0, now[0] + seconds)):
            with self.assertRaisesRegex(OutcomeUnknown, "STALE_FEEDBACK"):
                task._tool_action_once(
                    {}, "CLOSE", holding=True, timeout=1.0, action={}
                )
        self.assertGreater(task._tool_state.call_count, 1)
        task.tool.settled.assert_not_called()

    def test_tool_action_non_stale_error_fails_fast(self):
        task = self.action_task()
        task._tool_state.side_effect = ValueError("DEVICE_FAULT: gripper fault")
        sleep = Mock()
        with patch("rbnx_pick.tasks.time.time", return_value=100.0), \
                patch("rbnx_pick.tasks.time.monotonic", return_value=0.0), \
                patch("rbnx_pick.tasks.time.sleep", sleep):
            with self.assertRaisesRegex(OutcomeUnknown, "DEVICE_FAULT"):
                task._tool_action_once(
                    {}, "CLOSE", holding=True, timeout=15.0, action={}
                )
        self.assertEqual(task._tool_state.call_count, 1)
        sleep.assert_not_called()
