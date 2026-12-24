"""A direct tool command can change the load between two skill requests."""

import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from rbnx_pick.tasks import OutcomeUnknown, PickTasks


class CarryingSyncTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.journal = Path(folder.name) / "operations.json"
        self.held = dict(handle_id="block", profile_id="bench", tool_id="tool",
                         evidence=dict(sampled_at_unix_s=time.time() - 5))
        self.client = Mock()
        self.client.call.return_value = dict(
            opening_width_range_valid=False, grip_without_expected_object_width_supported=True
        )
        self.feedback()
        self.profile = dict(end_effector=dict(kind="gripper"), recovery=dict(max_attempts=1))
        self.op = dict(state="RUNNING", operation_id="next")

    def feedback(self, grasp=1, motion=2, *, age=0, faults=()):
        sec, ns = divmod(time.time_ns() - age * 10**9, 10**9)
        self.client.gripper_state.return_value = dict(
            faults=list(faults), state=dict(
                grasp_state=grasp, motion_state=motion, stamp=dict(sec=sec, nanosec=ns),
                opening_width_valid=False, opening_width_m=0.,
            ),
        )

    def start(self, kind="gripper"):
        config = dict(task_state_path=str(self.journal), profiles_path=__file__,
                      end_effector_provider_id="tool", end_effector_kind=kind)
        with patch("rbnx_pick.tasks.Workcell") as cell, patch("rbnx_pick.tasks.Profiles") as profiles:
            cell.return_value.config = {}
            cell.return_value.revision = "workcell"
            profiles.return_value.get.return_value = ("bench", self.profile)
            tasks = PickTasks(config, self.client)
        tasks._arm_ready = Mock(return_value={})
        tasks._go_named = Mock(return_value={})
        tasks._prepare_arm_for_pick = Mock()
        tasks._pick_attempt = Mock(return_value={})
        return tasks

    def test_home_after_external_open_needs_no_command_or_width(self):
        tasks = self.start()
        tasks.carrying = self.held
        result = tasks._home(self.op, "observe")
        self.assertFalse(result["holding"])
        self.client.gripper_state.assert_called_once_with()
        self.client.call.assert_not_called()
        tasks._go_named.assert_called_once()
        self.assertNotIn("release_evidence", self.op)
        self.assertIsNone(tasks.carrying)
        self.assertFalse(self.journal.exists())

    def test_pick_accepts_not_holding_even_at_partial_opening(self):
        tasks = self.start()
        tasks.carrying = self.held
        self.client.gripper_state.return_value["state"].update(
            opening_width_valid=True, opening_width_m=.025)
        self.client.call.return_value.update(opening_width_range_valid=True,
                                             min_opening_width_m=0., max_opening_width_m=.08)
        tasks._pick_only(self.op, "new block", "")
        self.client.gripper_state.assert_called_once_with()
        tasks._prepare_arm_for_pick.assert_called_once()
        tasks._pick_attempt.assert_called_once()
        self.assertIsNone(tasks.carrying)

    def test_unusable_or_occupied_feedback_keeps_handle_and_blocks_motion(self):
        for feedback, error in [
            (dict(grasp=0), "STALE_FEEDBACK"), (dict(grasp=3), "GRASP_SLIPPING"),
            (dict(grasp=2), "HOME_WITH_OBJECT_DISABLED"), (dict(motion=1), "DEVICE_NOT_READY"),
            (dict(age=10), "STALE_FEEDBACK"), (dict(faults=["fault"]), "DEVICE_FAULT"),
        ]:
            with self.subTest(feedback=feedback):
                self.feedback(**feedback)
                tasks = self.start()
                tasks.carrying = self.held
                with self.assertRaisesRegex(ValueError, error):
                    tasks._home(self.op, "home")
                with self.assertRaises(ValueError):
                    tasks._pick_only(self.op, "block", "")
                tasks._go_named.assert_not_called()
                tasks._prepare_arm_for_pick.assert_not_called()
                self.assertEqual(tasks.carrying, self.held)

    def test_empty_or_moving_feedback_blocks_place_before_planning(self):
        for grasp, motion, error in [(1, 2, "HOLD_NOT_CONFIRMED"), (2, 1, "DEVICE_NOT_READY")]:
            with self.subTest(grasp=grasp):
                tasks = self.start()
                tasks.carrying = self.held
                self.feedback(grasp, motion)
                with self.assertRaisesRegex(ValueError, error):
                    tasks._place_only(self.op, "bin", "bench", "")
                self.client.exchange.assert_not_called()

    def run_home(self, tasks, name="home"):
        op = tasks.submit("home", "same", {"pose_name": name})
        tasks.worker.join(2)
        self.assertFalse(tasks.worker.is_alive())
        return tasks.status(op["operation_id"])

    def test_restart_ignores_old_and_invalid_state_files(self):
        old = dict(operations=[dict(operation_id="old", request_id="same", state="RUNNING")],
                   carrying=self.held, recovery_required=True)
        for content in (json.dumps(old), "{truncated"):
            with self.subTest(content=content):
                self.journal.write_text(content)
                tasks = self.start()
                self.assertEqual(tasks.status(""), {"state": "IDLE"})
                self.assertIsNone(tasks.carrying)
                self.assertEqual(tasks.status("old")["error"]["code"], "UNKNOWN_OPERATION")
                self.assertEqual(self.run_home(tasks)["state"], "SUCCEEDED")
                self.assertEqual(self.journal.read_text(), content)

    def test_unknown_outcome_does_not_lock_the_next_request(self):
        tasks = self.start()
        tasks._go_named.side_effect = [OutcomeUnknown("lost reply"), {}]
        first = self.run_home(tasks)
        self.assertEqual(first["state"], "OUTCOME_UNKNOWN")
        self.assertNotIn("recovery_required", first)
        self.assertEqual(tasks.status(""), {"state": "IDLE"})
        second = self.run_home(tasks, "observe")
        self.assertEqual(second["state"], "SUCCEEDED")
        self.assertNotEqual(second["operation_id"], first["operation_id"])
        self.assertEqual(tasks.status(first["operation_id"])["error"]["code"], "UNKNOWN_OPERATION")
        self.assertEqual(self.client.gripper_state.call_count, 2)
        self.assertFalse(self.journal.exists())

    def test_active_run_is_exclusive_and_old_cancel_cannot_target_it(self):
        tasks = self.start()
        first = self.run_home(tasks)
        with patch("rbnx_pick.tasks.threading.Thread.start"):
            next_op = tasks.submit("home", "same", {"pose_name": "home"})
            with self.assertRaisesRegex(ValueError, "BUSY"):
                tasks.submit("home", "same", {"pose_name": "home"})
            self.assertEqual(tasks.cancel(first["operation_id"])["error"]["code"], "UNKNOWN_OPERATION")
            self.assertEqual(tasks.status("")["state"], "QUEUED")
            self.assertEqual(tasks.cancel(next_op["operation_id"])["state"], "CANCELING")

    def test_hand_uses_live_joint_bands_for_home(self):
        self.profile["end_effector"] = dict(
            kind="hand", release="open", postures={"open": {"finger": 0.}}, tolerance=.05,
            holding=dict(mode="joint_bands", joint_bands={"finger": [.5, .8]}),
        )
        tasks = self.start("hand")
        finger = dict(name="finger", value=.65)
        self.client.call.return_value = dict(
            state=dict(joints=[finger]), moving=False, faults=[], sampled_at_unix_s=time.time(),
            contact_forces_valid=False, contacts=[],
        )
        with self.assertRaisesRegex(ValueError, "HOME_WITH_OBJECT_DISABLED"):
            tasks._home(self.op, "home")
        tasks._go_named.assert_not_called()
        finger["value"] = 0.
        tasks._home(self.op, "home")
        self.assertIsNone(tasks.carrying)
