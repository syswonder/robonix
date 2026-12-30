"""Exercise shutdown without launching ROS or connecting to a robot."""

from itertools import count
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch


class ProcessGroupTests(unittest.TestCase):
    def setUp(self):
        provider = Mock()
        for hook in ("on_init", "on_activate", "on_deactivate", "on_shutdown"):
            getattr(provider, hook).side_effect = lambda fn: fn
        api = SimpleNamespace(Primitive=Mock(return_value=provider), Ok=lambda: True,
                              Err=lambda message: False)
        package = str(Path(__file__).resolve().parents[1])
        with patch.dict(sys.modules, robonix_api=api), patch.object(sys, "path", [package, *sys.path]):
            from ros2_robot_stack import main
        self.stack = main
        self.addCleanup(main._processes.clear)
        if not hasattr(signal, "SIGKILL"):
            posix_signal = patch.object(signal, "SIGKILL", 9, create=True)
            posix_signal.start()
            self.addCleanup(posix_signal.stop)

    def test_exited_leader_does_not_hide_surviving_child(self):
        self.stack._processes["livox"] = Mock(pid=101, poll=Mock(return_value=0))
        with patch.object(os, "killpg", create=True, side_effect=[None, ProcessLookupError]) as kill:
            self.assertTrue(self.stack.deactivate())
        self.assertEqual(kill.call_args_list, [call(101, signal.SIGINT), call(101, 0)])
        self.assertFalse(self.stack._processes)

    def test_failed_stop_blocks_restart_until_cleanup_succeeds(self):
        self.stack._processes["livox"] = Mock(pid=101, poll=Mock(return_value=0))
        with patch.object(os, "killpg", create=True) as kill, \
             patch("time.monotonic", side_effect=count(step=6)), \
             patch.object(self.stack, "_spawn") as spawn:
            self.assertFalse(self.stack.deactivate())
            self.assertFalse(self.stack.activate())
            spawn.assert_not_called()
            self.assertIn("livox", self.stack._processes)
            self.assertEqual([c.args[1] for c in kill.call_args_list if c.args[1]],
                             [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])
            kill.side_effect = ProcessLookupError
            self.assertTrue(self.stack.deactivate())
            self.assertFalse(self.stack._processes)

    def test_unverified_group_does_not_block_other_groups(self):
        self.stack._processes.update(livox=Mock(pid=101), super_lio=Mock(pid=102))

        def send(pid, sig):
            if pid == 101:
                raise PermissionError
            if sig == 0:
                raise ProcessLookupError

        with patch.object(os, "killpg", create=True, side_effect=send), \
             patch("time.monotonic", side_effect=count(step=6)):
            self.assertFalse(self.stack.deactivate())
        self.assertEqual(list(self.stack._processes), ["livox"])

    @unittest.skipUnless(sys.platform == "linux", "Linux process groups required")
    def test_live_group_after_leader_exit(self):
        # Keep both children in our session so this test can reap them directly.
        leader = subprocess.Popen([sys.executable, "-c",
                                   "import os,sys; os.setpgrp(); print('ready', flush=True); sys.stdin.read()"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(leader.wait, 5)
        self.addCleanup(leader.kill)
        self.addCleanup(leader.stdout.close)
        self.addCleanup(leader.stdin.close)
        self.assertTrue(select.select([leader.stdout], [], [], 5)[0])
        self.assertEqual(leader.stdout.readline(), b"ready\n")
        child = subprocess.Popen([sys.executable, "-c",
                                  "import os,signal,sys; os.setpgid(0,int(sys.argv[1])); "
                                  "signal.signal(signal.SIGINT, signal.SIG_DFL); print('ready', flush=True); "
                                  "signal.pause()", str(leader.pid)], stdout=subprocess.PIPE)
        self.addCleanup(child.wait, 5)
        self.addCleanup(child.kill)
        self.addCleanup(child.stdout.close)
        self.assertTrue(select.select([child.stdout], [], [], 5)[0])
        self.assertEqual(child.stdout.readline(), b"ready\n")
        leader.stdin.close()
        leader.wait(timeout=5)
        self.assertIsNone(child.poll())
        self.stack._processes["livox"] = leader
        reaper = threading.Thread(target=child.wait, daemon=True)
        reaper.start()
        self.assertTrue(self.stack.deactivate())
        reaper.join(timeout=2)
        self.assertEqual(child.returncode, -signal.SIGINT)
        self.assertFalse(self.stack._processes)
