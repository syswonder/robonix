"""Replay synthetic intermediate poses while the real checkpoint worker is blocked."""
import math
import tempfile
import threading
import time
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

from mapping_rbnx.slam_checkpoints import MappingSession
from mapping_rbnx.slam_guard import PoseJumpGuard, RuntimeGuard
from test_slam_checkpoints import fake_capture, fake_inspect


def message(stamp, pose):
    x, y, yaw = pose
    sec, ns = divmod(stamp, 10**9)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=ns)), pose=NS(pose=NS(
        position=NS(x=x, y=y), orientation=NS(w=math.cos(yaw/2), z=math.sin(yaw/2), x=0., y=0.))))


class GuardDuringSave(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.entered = threading.Event()
        self.release = threading.Event()

        def capture(directory):
            self.entered.set()
            if not self.release.wait(5):
                raise TimeoutError
            fake_capture(directory)

        inspect = patch('mapping_rbnx.slam_checkpoints.inspect_graph', side_effect=fake_inspect)
        inspect.start()
        self.addCleanup(inspect.stop)
        self.session = MappingSession(tmp.name, capture, threading.RLock())
        self.addCleanup(self.session.close)
        self.addCleanup(self.release.set)
        # Substitute the ROS transport only. Use actual worker, callbacks and guard.
        self.odom = {}
        g = self.session.guard = self.g = RuntimeGuard.__new__(RuntimeGuard)
        g.session = self.session
        g.sim_time = True
        self.transforms = {}
        g._latest_tf = self.transforms.get
        g.session_id = None
        g.pending = deque()
        g._lookup = self.odom.get
        self.session.begin()
        self.session.request()
        self.assertTrue(self.entered.wait(2))

    def finish(self, expected):
        self.release.set()
        deadline = time.monotonic()+3
        while time.monotonic() < deadline and self.session.status()['state'] == 'saving':
            time.sleep(.01)
        self.assertEqual(self.session.status()['state'], expected)

    def test_webots_correction_without_save_then_hard_fault(self):
        from mapping_rbnx import map_ops
        from mapping_rbnx.mapping_health import mapping_health
        self.finish("mapping")
        self.session.auto_save = False
        self.session.begin()
        stopped = threading.Event()
        self.session.on_suspect = lambda reason: stopped.set()
        self.g.truth = deque(maxlen=2048)
        with self.assertLogs("mapping_rbnx.slam_guard", level="WARNING") as logs:
            for i, x in enumerate((0., .62), 1):
                stamp = i*100_000_000
                self.odom[stamp] = (0., 0., 0.)
                self.g.observe_truth(message(stamp, (0., 0., 0.)))
                self.g.observe(message(stamp, (x, 0., math.radians(i-1))))
        self.assertIn("prev_truth=(100000000", " ".join(logs.output))
        self.assertIsNone(self.g._nearest_truth(400_000_000))
        deadline = time.monotonic()+2
        while self.session.status()["state"] == "mapping" and time.monotonic() < deadline:
            time.sleep(.01)
        status = self.session.status()
        self.assertTrue(status["review_pending"])
        self.assertFalse(stopped.is_set())
        self.assertFalse(self.session.request()["ok"])
        self.assertIsNone(status["last_checkpoint"])
        self.assertEqual(mapping_health(status, None, 0., now=status["started_at"]+10)["code"], "status_unavailable")
        with patch.object(map_ops, "_SLAM_SESSION", self.session), patch.object(
                map_ops, "active_algo", return_value="slam_toolbox"), patch.object(
                map_ops.lifecycle, "current", return_value={"mode": "mapping"}):
            mode = map_ops.get_mode_impl()
            def capture(directory):
                fake_capture(Path(directory))
                return {"engine_parameters": {"resolution": .05}}

            with tempfile.TemporaryDirectory() as maps, patch.object(
                    map_ops, "MAPS_DIR", maps), patch.object(
                    map_ops, "_slam_session", return_value=self.session), patch.object(
                    self.session, "capture", side_effect=capture), patch.object(
                    map_ops, "_mark_finalized"):
                result = map_ops.save_map_impl("reviewed")
                self.assertTrue(result["ok"], result)
                self.assertTrue((Path(maps)/"reviewed"/"posegraph.posegraph").is_file())
                self.assertTrue(self.session.status()["review_pending"])
        self.assertEqual(mode["mode"], "mapping")
        self.assertIn("0.62 m", mode["detail"])
        self.odom[300_000_000] = (0., 0., 0.)
        self.g.observe(message(300_000_000, (.62, 0., 0.)))
        self.session.check_health()
        self.assertEqual(self.g.guard.previous[0], 300_000_000)
        self.g.observe_odom(message(300_000_000, (0., 0., 0.)))
        self.g.observe_odom(message(400_000_000, (3., 0., 0.)))
        self.assertTrue(stopped.wait(2))
        self.assertFalse(self.session.status()["review_pending"])
        self.assertFalse(self.session.resume_review(status["session_id"], status["review_token"])["ok"])

    def test_missing_intermediate_tf_accumulates_small_corrections(self):
        # Same trajectory, with only the middle odom transform unavailable.
        for missing in (False, True):
            self.g.session_id = None
            self.odom.clear()
            for i in range(3):
                stamp = (i+1)*300_000_000
                if not missing or i != 1:
                    self.odom[stamp] = (0., 0., 0.)
                with patch("mapping_rbnx.slam_guard.time.monotonic", return_value=i*1.1):
                    self.g.observe(message(stamp, (.31*i, 0., 0.)))
            self.assertEqual(bool(self.g.pose_fault), missing)
        self.finish("suspect")

    def live_inputs(self, stamp, match, map_x=.8):
        self.g.observe_clock(NS(clock=message(stamp, (0., 0., 0.)).header.stamp))
        now = time.time()
        self.g.gate_status = (dict(bootstrap_state="ready", started_at=now-30,
                                   last_input_at=now, last_forwarded_at=now), now, time.monotonic())
        msg = message(stamp, (0., 0., 0.))
        self.g.observe_scan(NS(header=msg.header, ranges=[1.], range_min=.1, range_max=10.))
        self.g.observe_odom(msg)
        self.odom[stamp] = (0., 0., 0.)
        self.transforms.update(odom=(stamp, self.odom[stamp]), map=(stamp, (map_x, 0., 0.)))
        self.g.observe_progress(NS(data=[stamp, match]))

    def begin_review(self):
        for stamp, x in [(1_000_000_000, 0.), (2_000_000_000, .8)]:
            self.odom[stamp] = (0., 0., 0.)
            self.g.observe(message(stamp, (x, 0., 0.)))
        self.finish("suspect")
        status = self.session.status()
        return status["session_id"], status["review_token"]

    def test_stationary_resume_without_another_pose(self):
        identity = self.begin_review()
        self.live_inputs(2_100_000_000, 2_000_000_000)
        self.assertIn("stationary", self.session.resume_review(*identity)["detail"])
        self.live_inputs(2_500_000_000, 2_000_000_000)
        self.assertEqual(self.session.status()["review_blocker"], "")
        self.assertTrue(self.session.resume_review(*identity)["ok"])
        self.assertEqual(self.g.guard.previous[0], 2_000_000_000)
        self.assertEqual(self.session.status()["session_id"], identity[0])

    def test_stream_loss_after_valid_pose_and_recovery(self):
        identity = self.begin_review()
        self.live_inputs(3_000_000_000, 3_000_000_000)
        self.g.observe(message(3_000_000_000, (.8, 0., 0.)))
        self.assertEqual(self.session.status()["review_blocker"], "")
        later = time.monotonic()+600
        with patch("mapping_rbnx.slam_review.time.monotonic", return_value=later):
            self.assertFalse(self.session.resume_review(*identity)["ok"])
            # Frozen simulation clock and replay of the same timestamps.
            self.live_inputs(3_000_000_000, 3_000_000_000)
            self.assertIn("clock", self.session.resume_review(*identity)["detail"])
            self.live_inputs(603_000_000_000, 3_000_000_000)
            self.assertFalse(self.session.resume_review(*identity)["ok"])
            self.live_inputs(603_400_000_000, 3_000_000_000)
            self.assertTrue(self.session.resume_review(*identity)["ok"])

    def test_each_stream_and_tf_are_required_at_confirmation(self):
        identity = self.begin_review()
        self.live_inputs(2_100_000_000, 2_000_000_000)
        self.live_inputs(2_500_000_000, 2_000_000_000)
        for name in ("Lidar", "Odometry", "SLAM engine"):
            with self.subTest(stream=name), patch.dict(self.g.review.streams,
                    {name: (2_500_000_000, time.monotonic()-600)}):
                self.assertIn(name, self.session.resume_review(*identity)["detail"])
        for frame in ("odom", "map"):
            with self.subTest(frame=frame), patch.dict(self.transforms, {frame: None}):
                self.assertIn(frame, self.session.resume_review(*identity)["detail"])
        with patch.dict(self.odom, {2_500_000_000: (.5, 0., 0.)}):
            self.assertFalse(self.session.resume_review(*identity)["ok"])
        self.live_inputs(2_600_000_000, 0)
        self.assertFalse(self.session.resume_review(*identity)["ok"])
        self.assertEqual(self.session.status()["review_token"], identity[1])

    def test_confirm_current_graph_and_resume_checkpoints(self):
        def feed(i, x):
            self.odom[i] = (0., 0., 0.)
            self.g.observe(message(i, (x, 0., 0.)))

        def wait_for(predicate):
            deadline = time.monotonic() + 3
            while not predicate(self.session.status()) and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertTrue(predicate(self.session.status()), self.session.status())
            return self.session.status()

        feed(1, 0.)
        feed(2, .8)
        self.finish("suspect")
        status = self.session.status()
        sid, old = status["session_id"], status["review_token"]
        resume = self.session.resume_review
        self.assertFalse(resume(sid, old)["ok"])
        feed(3, 0.)  # The return jump requires its own review.
        token = wait_for(lambda s: s.get("review_token") != old)["review_token"]
        self.g.observe(message(4, (0., 0., 0.)))
        self.assertFalse(resume(sid, token)["ok"])
        self.odom[4] = (0., 0., 0.)
        self.g.retry_pending()
        self.live_inputs(4, 4, 0.)
        self.assertFalse(resume(sid, old)["ok"])
        self.assertFalse(resume("other", token)["ok"])
        self.assertTrue(resume(sid, token)["ok"])
        self.assertFalse(resume(sid, token)["ok"])
        status = self.session.status()
        self.assertEqual((status["session_id"], status["state"], status["error"]), (sid, "mapping", ""))
        self.assertTrue(status["checkpoint_auto_save"])
        self.assertNotIn("review_token", status)
        self.assertTrue(self.session.request()["ok"])
        saved = wait_for(lambda s: s["last_checkpoint"])["last_checkpoint"]
        feed(5, 1.)
        status = wait_for(lambda s: s.get("review_pending"))
        self.assertEqual(status["last_checkpoint"], saved)
        self.assertFalse(status["checkpoint_auto_save"])
        self.session.begin()
        self.assertFalse(resume(sid, status["review_token"])["ok"])

    def test_gradual_correction(self):
        # Rounded incident endpoints. Original intermediate samples were not recorded.
        cases = [
            (114, (-53.240,-5.616,-1.295), (-52.068,-11.681,-1.284),
             (-47.744,-2.705,-1.448), (-47.042,-8.357,-1.453)),
            (105, (-53.192,-3.508,-1.355), (-52.607,-8.124,-1.347),
             (-10.024,.479,-.020), (-5.834,.236,-.061))]
        for n, a, b, c, d in cases:
            old = PoseJumpGuard()
            old.update(0, a, c)
            self.assertIn('review', old.update(n, b, d))
            # Translate the second trajectory in time and start a fresh monitor.
            self.g.session_id = None
            for i in range(n+1):
                stamp = (1+i)*100_000_000
                self.odom[stamp] = tuple(x+(y-x)*i/n for x,y in zip(c,d))
                self.g.observe(message(stamp, tuple(x+(y-x)*i/n for x,y in zip(a,b))))
                self.assertEqual(self.g.guard.previous[0], stamp)
                self.assertIsNone(self.g.pose_fault)
        self.finish('mapping')
        self.assertIsNotNone(self.session.status()['last_checkpoint'])

    def test_transient_jump_survives_recovery_and_blocks_commit(self):
        for stamp, x in enumerate([0., .7, 0.], 1):
            self.odom[stamp] = (0., 0., 0.)
            self.g.observe(message(stamp, (x, 0., 0.)))
        self.assertIn('review', self.g.pose_fault)
        self.finish('suspect')
        self.assertEqual(self.session.store.list(), [])
        self.assertFalse(self.session.status()["checkpoint_auto_save"])
        self.session.begin()
        self.assertTrue(self.session.status()["checkpoint_auto_save"])
        self.assertIsNone(self.g())

    def test_delayed_tf_preserves_order_and_intermediate_jump(self):
        for i in (1, 3):
            self.odom[i] = (0., 0., 0.)
        for i in (1, 2, 3):
            self.g.observe(message(i, (.75 if i == 2 else 0., 0., 0.)))
        self.assertEqual(len(self.g.pending), 2)
        self.odom[2] = (0., 0., 0.)
        self.g.retry_pending()
        self.assertIn('review', self.g.pose_fault)
        self.finish('suspect')

    def _wait_at_commit(self, displacement):
        self.odom[1] = (0., 0., 0.)
        self.g.observe(message(1, (0., 0., 0.)))
        self.g.observe(message(2, (displacement, 0., 0.)))
        waiting = threading.Event()
        def lookup(stamp):
            if stamp == 2:
                waiting.set()
            return self.odom.get(stamp)
        self.g._lookup = lookup
        self.release.set()
        self.assertTrue(waiting.wait(2))
        self.assertEqual(self.session.store.list(), [])

    def test_commit_waits_for_delayed_tf_and_rejects_jump(self):
        self._wait_at_commit(.8)
        self.odom[2] = (0., 0., 0.)
        self.g.retry_pending()
        self.finish("suspect")
        self.assertEqual(self.session.store.list(), [])

    def test_commit_accepts_valid_delayed_tf(self):
        self._wait_at_commit(.8)
        self.odom[2] = (.8, 0., 0.)
        self.g.retry_pending()
        self.finish("mapping")
        self.assertEqual(len(self.session.store.list()), 1)

    def test_tf_timeout_rejects_only_save_and_preserves_latest(self):
        self.finish("mapping")
        latest = self.session.store.root / self.session.status()["session_id"] / "latest.json"
        before = latest.read_bytes()
        self.g.observe(message(2, (.8, 0., 0.)))
        self.assertTrue(self.session.request()["ok"])
        deadline = time.monotonic() + 3
        while not self.session.status()["error"] and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIn("odom TF", self.session.status()["error"])
        self.assertEqual(self.session.status()["state"], "mapping")
        self.assertEqual(latest.read_bytes(), before)
        self.assertEqual(len(self.session.store.list()), 1)
        with self.assertRaisesRegex(RuntimeError, "odom TF"):
            self.session.check_health()
        self.odom[3] = (0., 0., 0.)
        self.g.observe(message(3, (0., 0., 0.)))
        self.session.check_health()

    def test_tf_timeout_does_not_reset_anchor(self):
        self.odom[1] = self.odom[4_000_000_000] = (0., 0., 0.)
        self.g.observe(message(1, (0., 0., 0.)))
        with patch('mapping_rbnx.slam_guard.time.monotonic', return_value=0):
            self.g.observe(message(2, (0., 0., 0.)))
        self.g.observe(message(4_000_000_000, (1., 0., 0.)))
        self.finish('suspect')
