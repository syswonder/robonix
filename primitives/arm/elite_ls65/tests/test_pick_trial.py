from pathlib import Path
import sys
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
with patch.dict(sys.modules, {"pick_pilot_mcp": ModuleType("pick_pilot_mcp")}):
    from elite_arm.pick_trial import MotionJob, PickTrialRuntime


class MotionJobTests(unittest.TestCase):
    def setUp(self):
        settings = SimpleNamespace(pick_trial=True, motion_enabled=True)
        self.runtime = PickTrialRuntime(lambda: settings, lambda: None)

    def test_rejects_overlapping_motion(self):
        release = threading.Event()
        self.addCleanup(release.set)
        result = self.runtime._launch("test", lambda job: release.wait(2))
        with self.assertRaisesRegex(RuntimeError, "already in progress"):
            self.runtime._launch("second", lambda job: None)
        release.set()
        self.runtime._jobs[result["run_id"]].thread.join(2)
        self.assertEqual(self.runtime._jobs[result["run_id"]].state, "SUCCEEDED")

    def test_completed_history_stays_within_limit(self):
        for index in range(64):
            key = str(index)
            self.runtime._jobs[key] = MotionJob(key, "old", state="SUCCEEDED")
        result = self.runtime._launch("new", lambda job: None)
        self.runtime._jobs[result["run_id"]].thread.join(2)
        self.assertEqual(len(self.runtime._jobs), 64)
        self.assertNotIn("0", self.runtime._jobs)


if __name__ == "__main__":
    unittest.main()
