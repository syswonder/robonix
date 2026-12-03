# SPDX-License-Identifier: MulanPSL-2.0
"""Runner cleanup never adopts another run's resources or forces termination."""

import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import ci_resources


class CleanupTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.work = Path(self.temporary.name) / "_work"
        (self.work / "_temp").mkdir(parents=True)
        self.environment = patch.dict(os.environ, {
            "RUN_KEY": "200-1-cg", "RUNNER_TEMP": str(self.work / "_temp"),
            "RUNNER_NAME": "runner-one", "GITHUB_REPOSITORY": "owner/repo",
        })
        self.environment.start()
        self.addCleanup(self.environment.stop)
        self.calls = []
        self.running = False
        self.resists_term = False
        self.gone = False
        self.remove_after_term = False
        self.remove_before_rm = False
        self.ps = "abc ci-100-1-cg-sim\nother ci-999-1-cg-scene\nnear ci-100-1-cg2-sim"
        self.docker = patch.object(ci_resources, "docker", side_effect=self.fake_docker)
        self.docker.start()
        self.addCleanup(self.docker.stop)

    def fake_docker(self, *args, **kwargs):
        self.calls.append(args)
        if args[0] == "ps":
            if args[-1] == "{{.ID}}":
                return "other\nnear" if self.gone else "abc\nother\nnear"
            return self.ps
        if args[0] == "inspect":
            if self.gone:
                raise RuntimeError("container disappeared")
            return "true false" if self.running else "false false"
        if args[0] == "kill" and not self.resists_term:
            self.running = False
            self.gone = self.remove_after_term
        if args[0] == "rm":
            self.gone = self.gone or self.remove_before_rm
            if self.gone:
                raise RuntimeError("container disappeared")
        if args[:2] == ("volume", "ls"):
            return "ci-100-1-cg_data\nrobonix_ci_webots_cache\nci-999-1-cg_data\nci-100-1-cg2_data"
        if args[:2] == ("network", "ls"):
            return "ci-100-1-cg_default\nci-999-1-cg_default"
        return ""

    def ledger(self):
        return next((self.work / ".robonix-ci").glob("*/run-key"))

    def record_previous(self):
        with patch.dict(os.environ, {"RUN_KEY": "100-1-cg"}):
            ci_resources.run("begin")
        self.calls.clear()

    def test_begin_recovers_previous_run_before_recording_current(self):
        self.record_previous()
        self.running = True
        ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "200-1-cg\n")
        self.assertIn(("kill", "--signal=TERM", "abc"), self.calls)
        self.assertIn(("rm", "abc"), self.calls)
        self.assertIn(("volume", "rm", "ci-100-1-cg_data"), self.calls)
        self.assertIn(("network", "rm", "ci-100-1-cg_default"), self.calls)
        removed = [args[-1] for args in self.calls if "rm" in args]
        self.assertEqual(set(removed), {"abc", "ci-100-1-cg_data", "ci-100-1-cg_default"})

    def test_running_container_is_never_removed_and_ledger_survives(self):
        self.record_previous()
        self.running = self.resists_term = True
        with patch.object(ci_resources.time, "monotonic", side_effect=[0, 0, 0, 41, 41]):
            with self.assertRaisesRegex(RuntimeError, "did not stop"):
                ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "100-1-cg\n")
        self.assertFalse(any("rm" in args for args in self.calls))

    def test_bad_ledger_key_fails_without_docker_calls(self):
        self.record_previous()
        self.ledger().write_text("100-1-cg.*\n")
        with self.assertRaisesRegex(RuntimeError, "invalid CI run key"):
            ci_resources.run("begin")
        self.assertEqual(self.calls, [])

    def test_end_rejects_a_different_run(self):
        self.record_previous()
        with self.assertRaisesRegex(RuntimeError, "still belongs"):
            ci_resources.run("end")
        self.assertEqual(self.calls, [])

    def test_other_runner_ledger_is_not_recovered(self):
        self.record_previous()
        with patch.dict(os.environ, {"RUNNER_NAME": "runner-two"}):
            ci_resources.run("begin")
        self.assertEqual(self.calls, [])
        keys = sorted(p.read_text().strip() for p in (self.work / ".robonix-ci").glob("*/run-key"))
        self.assertEqual(keys, ["100-1-cg", "200-1-cg"])

    def test_end_clears_ledger_only_after_success(self):
        self.record_previous()
        ledger = self.ledger()
        with patch.dict(os.environ, {"RUN_KEY": "100-1-cg"}):
            ci_resources.run("end")
        self.assertFalse(ledger.exists())

    def test_inspection_failure_keeps_ledger(self):
        self.record_previous()
        with patch.object(ci_resources, "docker", side_effect=RuntimeError("daemon unavailable")):
            with self.assertRaisesRegex(RuntimeError, "daemon unavailable"):
                ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "100-1-cg\n")

    def test_auto_removed_container_after_term_allows_cleanup(self):
        self.record_previous()
        self.running = self.remove_after_term = True
        ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "200-1-cg\n")

    def test_container_disappearing_before_rm_allows_cleanup(self):
        self.record_previous()
        self.remove_before_rm = True
        ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "200-1-cg\n")

    def test_failed_inspect_of_existing_container_keeps_ledger(self):
        self.record_previous()

        def failing_inspect(*args, **kwargs):
            if args[0] == "inspect":
                raise RuntimeError("permission denied")
            return self.fake_docker(*args, **kwargs)

        with patch.object(ci_resources, "docker", side_effect=failing_inspect):
            with self.assertRaisesRegex(RuntimeError, "permission denied"):
                ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "100-1-cg\n")

    def test_failed_absence_check_keeps_ledger(self):
        self.record_previous()

        def failing_refresh(*args, **kwargs):
            if args[0] == "inspect" or args[-1] == "{{.ID}}":
                raise RuntimeError("daemon unavailable")
            return self.fake_docker(*args, **kwargs)

        with patch.object(ci_resources, "docker", side_effect=failing_refresh):
            with self.assertRaisesRegex(RuntimeError, "daemon unavailable"):
                ci_resources.run("begin")
        self.assertEqual(self.ledger().read_text(), "100-1-cg\n")


if __name__ == "__main__":
    unittest.main()
