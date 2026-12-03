# SPDX-License-Identifier: MulanPSL-2.0
"""Suite time accumulates across steps but not between them."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import ci_suite


class SuiteBudgetTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        environment = patch.dict(os.environ, RUNNER_TEMP=directory.name)
        environment.start()
        self.addCleanup(environment.stop)
        self.state = Path(directory.name, "robonix-ci-suite-seconds")
        self.state.write_text("0")

    def test_wait_between_steps_does_not_consume_budget(self):
        with patch.object(ci_suite.time, "monotonic", side_effect=[0, 100, 10000, 10050]), \
             patch.object(ci_suite.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run:
            self.assertEqual(ci_suite.run("first.sh"), 0)
            self.assertEqual(ci_suite.run("second.sh"), 0)
        self.assertEqual(float(self.state.read_text()), 150)
        self.assertEqual(run.call_args.args[0][3], "7100.0s")

    def test_timeout_and_failure_are_charged_and_propagated(self):
        for status in (1, 124):
            with self.subTest(status=status), \
                 patch.object(ci_suite.time, "monotonic", side_effect=[0, 10]), \
                 patch.object(ci_suite.subprocess, "run", return_value=subprocess.CompletedProcess([], status)) as run:
                self.assertEqual(ci_suite.run("step.sh", 10), status)
                self.assertEqual(run.call_args.args[0][3], "10s")
        self.assertEqual(float(self.state.read_text()), 20)

    def test_no_execution_after_budget_exhaustion(self):
        self.state.write_text("7200")
        with patch.object(ci_suite.subprocess, "run") as run:
            self.assertEqual(ci_suite.run("never.sh"), 124)
            run.assert_not_called()

    def test_real_shell_failure_and_pipefail(self):
        script = self.state.with_name("step.sh")
        script.write_text("false | cat\necho unexpected\n")
        self.assertEqual(ci_suite.run(str(script)), 1)
        self.assertGreater(float(self.state.read_text()), 0)

    def test_real_step_timeout(self):
        script = self.state.with_name("step.sh")
        marker = self.state.with_name("should-not-run")
        script.write_text(f"sleep 2\ntouch '{marker}'\n")
        self.assertEqual(ci_suite.run(str(script), 0.05), 124)
        self.assertFalse(marker.exists())
        self.assertGreaterEqual(float(self.state.read_text()), 0.05)


if __name__ == "__main__":
    unittest.main()
