"""Private deployment cleanup. No processes, ROS graph or robot are started."""

import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
from indoor_session import shutdown_boot

sys.path.pop(0)


@patch("indoor_session.subprocess.run")
class ShutdownTests(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.manifest = Path(directory.name) / "robonix_manifest.yaml"
        self.state = self.manifest.parent / "rbnx-boot/state.json"
        self.state.parent.mkdir()
        self.state.touch()
        self.boot = Mock(pid=123, args=["rbnx", "boot"], returncode=None)
        self.boot.poll.return_value = None

    def test_boot_owns_normal_shutdown(self, external):
        def reaped(timeout):
            self.boot.terminate.assert_called_once_with()
            external.assert_not_called()
            self.state.unlink()
            self.boot.returncode = 0

        self.boot.wait.side_effect = reaped
        shutdown_boot(self.boot, self.manifest)
        self.boot.kill.assert_not_called()
        external.assert_not_called()

    def test_exited_owner_without_state_is_not_signalled(self, external):
        self.boot.poll.return_value = self.boot.returncode = 0
        self.state.unlink()
        shutdown_boot(self.boot, self.manifest)
        self.boot.terminate.assert_not_called()
        external.assert_not_called()

    def test_failed_owner_preserves_error_and_uses_only_its_manifest(self, external):
        self.boot.poll.return_value = self.boot.returncode = 1
        with self.assertRaises(subprocess.CalledProcessError):
            shutdown_boot(self.boot, self.manifest)
        self.boot.terminate.assert_not_called()
        external.assert_called_once()
        self.assertEqual(
            external.call_args.args[0], ["rbnx", "shutdown", "-f", str(self.manifest.resolve())]
        )
        self.assertTrue(external.call_args.kwargs["check"])

    def test_timeout_reaps_supervisor_before_checked_fallback(self, external):
        def wait(timeout):
            external.assert_not_called()
            if not self.boot.kill.called:
                raise subprocess.TimeoutExpired("rbnx boot", timeout)
            self.boot.returncode = -9

        self.boot.wait.side_effect = wait
        with self.assertRaises(subprocess.CalledProcessError):
            shutdown_boot(self.boot, self.manifest)
        self.boot.kill.assert_called_once_with()
        external.assert_called_once()
