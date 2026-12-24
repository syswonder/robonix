import unittest
from unittest.mock import Mock, patch

from rbnx_pick.tasks import PickTasks


class ArmPrecheckTests(unittest.TestCase):
    def task(self, states):
        task = PickTasks.__new__(PickTasks)
        task.active_profile = {
            "minimum_motion_check": "endpoint_only",
            "execution": {"auto_enable_arm": False, "arm_enable_timeout_s": 10.0},
        }
        task._check_cancel = Mock()
        task._update = Mock()
        task._stage = Mock()
        task._inspect_arm = Mock(side_effect=states)
        return task

    def state(self, **overrides):
        return {
            "pose_valid": True,
            "pose": {"frame_id": "base"},
            "pose_move_supported": True,
            "linear_move_supported": True,
            "check_level": "endpoint_only",
            "faults": [],
            "stationary": True,
            "enabled": True,
            "ready": True,
            **overrides,
        }

    def test_transient_not_ready_is_retried(self):
        task = self.task([self.state(stationary=False, ready=False), self.state()])
        with patch("rbnx_pick.tasks.time.sleep"):
            pose = task._prepare_arm_for_pick({})
        self.assertEqual(pose, {"frame_id": "base"})
        self.assertEqual(task._inspect_arm.call_count, 2)

    def test_persistent_not_ready_reports_measured_state(self):
        bad = self.state(stationary=False, ready=False, faults=["protective stop"])
        task = self.task([bad, bad])
        with patch("rbnx_pick.tasks.time.sleep"), \
                patch("rbnx_pick.tasks.time.monotonic", side_effect=[0.0, 3.0]):
            with self.assertRaisesRegex(ValueError, "stationary=False.*protective stop"):
                task._prepare_arm_for_pick({})
