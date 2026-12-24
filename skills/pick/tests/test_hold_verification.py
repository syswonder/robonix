import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from rbnx_pick.tasks import PickTasks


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
