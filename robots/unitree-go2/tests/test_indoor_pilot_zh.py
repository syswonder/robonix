"""Exercise the indoor Pilot's task lifetime without ROS or a motion provider."""

import sys
import unittest
from pathlib import Path
from threading import Event
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
import indoor_pilot as pilot

sys.path.pop(0)


class Tasks(unittest.TestCase):
    def setUp(self):
        self.stops = {"A": (1.0, 0.0, 0.0), "B": (2.0, 1.0, 0.2), "C": (4.0, 2.0, 0.8)}
        patcher = patch.object(pilot.route, "waypoints", return_value=self.stops)
        self.read = patcher.start()
        self.addCleanup(patcher.stop)
        self.run = Mock(return_value=0)
        self.tasks = pilot.NavigationTasks(self.run)
        self.tasks.init({"map_id": "floor1", "execute": True})
        self.rpc = Mock()
        self.rpc.is_active.return_value = self.rpc.add_callback.return_value = True

    def stream(self, text="去A", session="here", **context):
        return self.tasks.submit(session, text, context, self.rpc)

    def last(self, *a, **kw):
        return list(self.stream(*a, **kw))[-1]

    def test_passive_profile_and_explicit_preview(self):
        def preview(args, targets, cancel, observe):
            self.assertFalse(args.execute)
            self.assertEqual(args.map, "floor1")
            self.assertEqual(targets, list(self.stops.items()))
            for length in [1.4, 1.5, 2.6]:
                observe("plan", {"length_m": length})
            return 0

        self.run.side_effect = preview
        self.assertIn("5.50 米", self.last("预览经过A和B到C")[1])
        self.tasks.init({"map_id": "floor1"})
        message = self.last("依次去A、B和C")[1]
        self.assertIn("仅预览", message)
        self.assertIn("5.50 米", message)

    def test_single_station_and_through_share_ordered_runner(self):
        def move(args, targets, cancel, observe):
            self.assertTrue(args.execute)
            self.assertIsNone(args.leg_timeout)
            for label, _ in targets:
                observe("plan", {"length_m": 1})
                if args.through and label != "C":
                    observe("near", {"name": label})
                else:
                    observe("goal_accepted", {})
                    observe("arrived", {"name": label})
            return 0

        self.run.side_effect = move
        self.assertIn("已到达终点A", self.last()[1])
        self.assertIn("已依次到达A、B、C", self.last("依次去A、B和C")[1])
        self.assertFalse(self.run.call_args.args[0].through)
        rows = list(self.stream("经过A和B，最后到C"))
        self.assertTrue(self.run.call_args.args[0].through)
        self.assertEqual(self.run.call_args.args[1], list(self.stops.items()))
        self.assertIn(("in_progress", "经过B附近。"), rows)
        self.assertNotIn(("in_progress", "已到达B。"), rows)
        self.assertIn("已到达终点C", rows[-1][1])
        self.assertIsNone(self.tasks.active)

    def test_empty_point_table_teaches_mark_and_reloads_on_the_next_request(self):
        self.read.return_value = {}
        self.assertIn("./go2 mark floor1", self.last("去A")[1])
        self.read.return_value = self.stops
        self.assertIn("A、B、C", self.last("有哪些地点")[1])
        self.read.side_effect = ValueError("invalid file")
        self.assertEqual(self.last("有哪些地点"), ("failed", "invalid file"))
        self.run.assert_not_called()

    def test_incomplete_or_unknown_request_never_runs(self):
        self.assertEqual(self.last("先去A然后去D")[0], "failed")
        self.assertEqual(self.last("去A", steer=True)[0], "failed")
        self.assertIn("A、B、C", self.last("有哪些地点")[1])
        self.assertIn("预览", self.last("帮助")[1])
        self.run.assert_not_called()

    def test_arrival_does_not_imply_a_confirmed_gait_restore(self):
        def arrive(args, targets, cancel, observe):
            observe("classic_request", {"phase": "start"})
            observe("classic_ready", {"requested": True})
            observe("arrived", {"name": "A"})
            observe("classic_unconfirmed", {"phase": "arrival"})
            return 0

        self.run.side_effect = arrive
        rows = list(self.stream())
        self.assertIn(("in_progress", "已确认经典步态 2010。"), rows)
        self.assertEqual(rows[-1][0], "done")
        self.assertIn("已到达终点A", rows[-1][1])
        self.assertIn("未确认恢复", rows[-1][1])

    def test_cleanup_failure_is_reported_instead_of_success(self):
        self.run.side_effect = RuntimeError("release failed")
        with self.assertLogs(level="ERROR"):
            self.assertEqual(self.last(), ("failed", "导航中止。release failed"))
        self.assertIsNone(self.tasks.active)

    def test_request_already_gone(self):
        self.rpc.add_callback.return_value = False
        self.assertEqual(list(self.stream()), [])
        self.assertIsNone(self.tasks.active)
        self.run.assert_not_called()

    def active(self):
        finished = Event()

        def wait_for_cancel(args, targets, cancel, observe):
            observe("goal_accepted", {})
            if not cancel.wait(4):
                raise AssertionError("cancel was not propagated")
            finished.set()
            return 130

        self.run.side_effect = wait_for_cancel
        stream = self.stream("依次去A和B")
        self.addCleanup(stream.close)
        self.assertIn("逐站", next(stream)[1])
        self.assertIn("正在前往A", next(stream)[1])
        return stream, finished

    def test_cancel_does_not_need_readable_map_or_new_turn(self):
        stream, finished = self.active()
        self.assertIn("正在前往A", self.last("导航状态")[1])
        self.assertIn("没有排队", self.last("去C", session="other")[1])
        self.assertIn("没有正在执行", self.last("取消导航", session="other")[1])
        self.assertFalse(finished.is_set())
        self.read.side_effect = OSError("waypoint file unavailable")
        self.assertEqual(self.last("取消导航", steer=True)[0], "superseded")
        self.assertTrue(finished.is_set())
        self.assertIn("已取消", list(stream)[-1][1])
        self.assertEqual(self.run.call_count, 1)
        self.assertIsNone(self.tasks.active)

    def test_abort_and_session_close_each_cancel_the_owner(self):
        for key in ["abort_turn", "session_end"]:
            with self.subTest(key=key):
                stream, finished = self.active()
                self.assertIn("已取消", self.last("", **{key: True})[1])
                self.assertTrue(finished.is_set())
                self.assertEqual(list(stream)[-1][0], "superseded")

    def test_transport_disconnect_and_stream_close(self):
        stream, finished = self.active()
        self.rpc.add_callback.call_args.args[0]()
        self.assertIn("已取消", list(stream)[-1][1])
        self.assertTrue(finished.is_set())
        stream, finished = self.active()
        stream.close()
        self.assertTrue(finished.is_set())
        self.assertIsNone(self.tasks.active)

    def test_deactivation_joins_active_route_and_stops_accepting_work(self):
        stream, finished = self.active()
        self.tasks.shutdown()
        self.assertTrue(finished.is_set())
        self.assertEqual(list(stream)[-1][0], "superseded")
        self.assertEqual(self.last()[0], "failed")
        self.run.assert_called_once()
