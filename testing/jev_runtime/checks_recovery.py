# SPDX-License-Identifier: MulanPSL-2.0
"""Run explicitly with MuJoCo and generated Robonix clients installed."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from harness import CONTRACT, plan
from recovery import Episode, FAULTS


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.episode = Episode("wrong", None, Path(temp.name))

    def test_no_retarget_before_stop_or_during_motion(self):
        with self.assertRaisesRegex(ValueError, "unexpected action"):
            self.episode.pick("retarget")
        with self.episode.lock, self.assertRaisesRegex(ValueError, "busy"):
            self.episode.pick("start")
        self.assertEqual(self.episode.actions, [])

    def test_unconfirmed_stop_blocks_recovery(self):
        with patch("recovery.settle", return_value=False):
            with self.assertRaisesRegex(ValueError, "NO_RETRY wrong confirmed=False"):
                self.episode.pick("start")
        with self.assertRaisesRegex(ValueError, "unexpected action"):
            self.episode.pick("retarget")

    def test_repeated_fault_consumes_only_one_retry(self):
        with patch("recovery.expected", return_value="wrong"):
            with self.assertRaisesRegex(ValueError, "JEV_STOPPED wrong"):
                self.episode.pick("start")
            before = self.episode.data.time
            with self.assertRaisesRegex(ValueError, "NO_RETRY wrong"):
                self.episode.pick("retarget")
            self.assertGreater(self.episode.data.time, before + 7)
            with self.assertRaisesRegex(ValueError, "unexpected action"):
                self.episode.pick("retarget")

    def test_stale_request_does_not_start_another_check(self):
        self.episode.decide = lambda frames: "wrong"
        with patch("recovery.time.sleep"), patch("recovery.ThreadPoolExecutor") as pool:
            submit = pool.return_value.__enter__.return_value.submit
            submit.return_value.done.return_value = False
            with self.assertRaisesRegex(ValueError, "NO_RETRY stale"):
                self.episode.pick("start")
            submit.assert_called_once()
            submit.return_value.result.assert_not_called()
        self.assertIsNone(self.episode.allowed)

    def test_missing_evidence_cannot_authorize_retry(self):
        for reason in ("uncertain", "stale", "late", "timeout", "invalid", "http_503"):
            with self.subTest(reason=reason), patch("recovery.settle", return_value=True):
                self.episode.allowed = None
                self.episode.actions = ["start"]
                with self.assertRaisesRegex(ValueError, "NO_RETRY"):
                    self.episode.halt(reason, 8)
                self.assertIsNone(self.episode.allowed)

    def test_planner_requires_matching_failure(self):
        caps = ["gripper.pick_pick"]
        leaf = dict(contract_id=CONTRACT, success=False)
        for fault in FAULTS:
            failed = dict(leaf, error=f"tool error: JEV_STOPPED {fault}; cleanup")
            node = plan([failed], caps)["rtdl"]["children"][0]
            self.assertEqual(node["args"], {"action": "retarget"})
            for history in ([failed, failed], [dict(failed, contract_id="other")],
                            [dict(leaf, error="NO_RETRY wrong")],
                            [dict(leaf, error="JEV_STOPPED uncertain")]):
                reply = plan(history, caps)
                self.assertEqual(reply["task_updates"][0]["status"], "failed")
                self.assertFalse(reply["rtdl"]["children"])
