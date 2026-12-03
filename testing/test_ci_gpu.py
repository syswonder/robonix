# SPDX-License-Identifier: MulanPSL-2.0
"""GPU selection and rechecks use synthetic driver responses only."""

from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import ci_gpu


INVENTORY = [["0", "GPU-zero", "32000", "0"], ["1", "GPU-one", "32000", "0"]]


class GpuTests(unittest.TestCase):
    def setUp(self):
        self.clock = 0
        self.sleeps = []
        self.output = io.StringIO()
        for mock in (patch.dict(os.environ, {}, clear=True),
                     patch.object(ci_gpu.time, "monotonic", side_effect=lambda: self.clock),
                     patch.object(ci_gpu.time, "sleep", side_effect=self.sleep),
                     redirect_stdout(self.output)):
            mock.__enter__()
            self.addCleanup(mock.__exit__, None, None, None)

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.clock += seconds

    def test_all_busy_then_one_frees_up(self):
        with patch.object(ci_gpu, "query", side_effect=[
            INVENTORY, [["GPU-zero"], ["GPU-one"], ["GPU-one"]],
            INVENTORY, [["GPU-zero"]],
        ]):
            self.assertEqual(ci_gpu.wait(None, None, 1000, 4096), ("1", "GPU-one"))
        self.assertEqual(self.sleeps, [60])
        self.assertIn("GPU 1: 2 compute processes", self.output.getvalue())

    def test_chosen_card_taken_mid_leg_waits_even_with_another_free(self):
        with tempfile.TemporaryDirectory() as directory:
            os.environ.update(RUNNER_TEMP=directory, GITHUB_ENV=directory + "/env",
                              ROBONIX_CI_JOB_STARTED="0")
            with patch.object(ci_gpu, "query", side_effect=[INVENTORY, []]):
                ci_gpu.main()
            with patch.object(ci_gpu, "query", side_effect=[
                INVENTORY, [["GPU-zero"]], INVENTORY, [],
            ]):
                ci_gpu.main()
            self.assertEqual(Path(directory, "robonix-ci-gpu").read_text(), "0 GPU-zero\n")
            self.assertEqual(Path(directory, "env").read_text().count("CUDA_VISIBLE_DEVICES=GPU-zero"), 2)
        self.assertEqual(self.sleeps, [60])

    def test_transient_failures_and_malformed_responses_retry_privately(self):
        for failed in (subprocess.CalledProcessError(124, "nvidia-smi", stderr="private-process"),
                       [["malformed-private-output"]]):
            with self.subTest(failed=type(failed)), patch.object(ci_gpu, "query", side_effect=[
                INVENTORY, failed, INVENTORY, [],
            ]):
                self.assertEqual(ci_gpu.wait(None, None, 1000, 4096), ("0", "GPU-zero"))
        self.assertEqual(self.sleeps, [60, 60])
        self.assertNotIn("private", self.output.getvalue())

    def test_inventory_query_failure_retries(self):
        with patch.object(ci_gpu, "query", side_effect=[
            subprocess.CalledProcessError(1, "nvidia-smi"), INVENTORY, [],
        ]):
            self.assertEqual(ci_gpu.wait(None, None, 1000, 4096), ("0", "GPU-zero"))
        self.assertEqual(self.sleeps, [60])

    def test_allowlist_unset_set_and_legacy_input(self):
        for environment, expected in (({}, None), ({"ROBONIX_CI_GPU_IDS": "1, 0"}, {"0", "1"}),
                                     ({"ROBONIX_CI_GPU_IDS_VAR": "1"}, {"1"}),
                                     ({"ROBONIX_CI_GPU_ID": "0"}, {"0"}),
                                     ({"ROBONIX_CI_GPU_ID_INPUT": "1"}, {"1"})):
            with self.subTest(environment=environment), patch.dict(os.environ, environment, clear=True):
                self.assertEqual(ci_gpu.candidates(), expected)
                with patch.object(ci_gpu, "query", side_effect=[INVENTORY, []]):
                    selected = ci_gpu.wait(ci_gpu.candidates(), None, 1000, 4096)
                self.assertIn(selected[0], expected or {"0", "1"})

    def test_invalid_or_conflicting_allowlist_fails_before_query(self):
        for environment in ({"ROBONIX_CI_GPU_IDS": "0,,1"},
                            {"ROBONIX_CI_GPU_IDS": "0", "ROBONIX_CI_GPU_ID_INPUT": "1"}):
            with patch.dict(os.environ, environment), self.assertRaises(ValueError):
                ci_gpu.candidates()

    def test_missing_or_replaced_chosen_gpu_is_never_substituted(self):
        with patch.object(ci_gpu, "query", side_effect=[INVENTORY, []]):
            with self.assertRaises(TimeoutError):
                ci_gpu.wait(None, ("0", "GPU-replaced"), 60, 4096)
        self.assertEqual(self.sleeps, [60])

    def test_wait_deadline_and_capacity_guard(self):
        with patch.object(ci_gpu, "query", side_effect=[
            [["0", "GPU-zero", "32000", "600"]], [],
        ]):
            with self.assertRaises(TimeoutError):
                ci_gpu.wait(None, None, 30, 4096)
        self.assertEqual(self.sleeps, [30])

    def test_queries_are_bounded_and_request_no_process_identity(self):
        with patch.object(ci_gpu.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "GPU-zero\n")) as run:
            self.assertEqual(ci_gpu.query("--query-compute-apps=gpu_uuid"), [["GPU-zero"]])
        self.assertEqual(run.call_args.args[0], ["timeout", "5", "nvidia-smi",
                         "--query-compute-apps=gpu_uuid", "--format=csv,noheader,nounits"])


if __name__ == "__main__":
    unittest.main()
