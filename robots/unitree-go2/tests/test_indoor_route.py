import sys
import unittest
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
import route

sys.path.pop(0)


class RouteTests(unittest.TestCase):
    def setUp(self):
        self.status = dict(
            mode="localization",
            has_map=True,
            map_id="hall",
            generation=2,
            localization=dict(phase="ready"),
        )
        self.t = Mock(run_id="", number=0)

        def plan(goal, start=None):
            self.t.planned = goal
            self.t.number += 1

        def go(i, stack):
            self.t.planned = None

        self.t.plan.side_effect = plan
        self.t.go.side_effect = go
        self.points = [("A", (0.0, 1.0, 0.0)), ("B", (2.0, 3.0, 0.8)), ("C", (4.0, 5.0, 3.1))]

    def runroute(self, active=True):
        route.route(self.t, ExitStack(), "hall", self.points, active, lambda: self.status)

    def test_plan_no_arm(self):
        self.runroute(False)
        self.t.go.assert_not_called()
        self.assertEqual(self.t.plan.call_args_list[2].kwargs["start"], self.points[1][1])

    def test_three_legs(self):
        self.runroute()
        self.assertEqual(self.t.go.call_count, 3)
        self.assertTrue(all(x.kwargs["start"] is None for x in self.t.plan.call_args_list))

    def test_through_plans_all_legs_then_launches_one_route(self):
        self.t.distance_m = 2.0
        route.route(
            self.t, ExitStack(), "hall", self.points, True, lambda: self.status, through=True
        )
        starts = [c.kwargs["start"] for c in self.t.plan.call_args_list]
        self.assertEqual(starts, [None, self.points[0][1], self.points[1][1]])
        self.assertEqual(self.t.via, [pose for _, pose in self.points[:-1]])
        self.assertEqual(self.t.distance_m, 6)
        self.t.go.assert_called_once()
        self.assertEqual(self.t.go.call_args.args[0], 3)
        self.assertEqual(
            [c.kwargs["name"] for c in self.t.log.call_args_list if c.args[0] == "arrived"],
            ["C"],
        )

    def test_through_missing_last_plan_sends_nothing(self):
        self.t.distance_m = 1.0

        def plan(goal, start=None):
            self.t.planned = goal if goal != self.points[-1][1] else None

        self.t.plan.side_effect = plan
        with self.assertRaisesRegex(RuntimeError, "No path to C"):
            route.route(
                self.t, ExitStack(), "hall", self.points, True, lambda: self.status, through=True
            )
        self.t.go.assert_not_called()

    def test_through_preview_never_arms(self):
        self.t.distance_m = 1.0
        route.route(
            self.t, ExitStack(), "hall", self.points, False, lambda: self.status, through=True
        )
        self.t.go.assert_not_called()
        self.assertEqual(
            [c.kwargs["via"] for c in self.t.log.call_args_list if c.args[0] == "waypoint"],
            [True, True, False],
        )

    def test_cli_automatic_timeout_and_explicit_overrides(self):
        with (
            patch.object(route, "targets_for", return_value=self.points),
            patch.object(route, "run") as invoke,
        ):
            route.main(["plan", "hall", "C"])
            self.assertIsNone(invoke.call_args.args[0].leg_timeout)
            self.assertFalse(invoke.call_args.args[0].through)
            route.main(["plan", "hall", "A", "B", "C", "--through", "--leg-timeout", "900"])
            args = invoke.call_args.args[0]
            self.assertTrue(args.through)
            self.assertFalse(args.execute)
            self.assertEqual(args.leg_timeout, 900)

    def test_stop_on_cancel(self):
        self.t.go.side_effect = RuntimeError("CANCELED")
        with self.assertRaisesRegex(RuntimeError, "CANCELED"):
            self.runroute()
        self.assertEqual(self.t.go.call_count, 1)

    def test_replan_after_map_switch(self):
        def moved(*a, **k):
            self.status["generation"] += 1

        self.t.plan.side_effect = moved
        with self.assertRaisesRegex(RuntimeError, "changed"):
            self.runroute()
        self.t.go.assert_not_called()

    def test_edit_during_planning(self):
        grid = self.status["navigation_grid"] = dict(map_id="hall", revision="original", error="")
        self.t.plan.side_effect = lambda *a, **k: grid.update(revision="edited")
        with self.assertRaisesRegex(RuntimeError, "changed"):
            self.runroute()
        self.t.go.assert_not_called()

    def test_wrong_or_faulted_grid(self):
        for grid in (dict(error="failed"), dict(map_id="wrong")):
            with self.subTest(grid=grid), self.assertRaises(RuntimeError):
                self.status["navigation_grid"] = grid
                self.runroute()
        self.t.go.assert_not_called()

    def test_cli_preview_is_default(self):
        with (
            patch.object(route, "targets_for", return_value=self.points),
            patch.object(route, "run") as invoke,
        ):
            route.main(["plan", "hall", "A", "B", "C"])
            self.assertFalse(invoke.call_args.args[0].execute)
            route.main(["plan", "hall", "A", "B", "C", "--execute"])
            self.assertTrue(invoke.call_args.args[0].execute)

    def test_reject_unlocalized(self):
        self.status["localization"]["phase"] = "waiting"
        with self.assertRaises(RuntimeError):
            self.runroute()
        self.t.go.assert_not_called()

    def test_plan_missing(self):
        self.t.plan.side_effect = None
        self.t.planned = None
        with self.assertRaises(RuntimeError):
            self.runroute()
        self.t.go.assert_not_called()

    def test_bad_pose(self):
        with self.assertRaises(ValueError):
            route.checked((0.0, 1.0, float("nan")))

    def test_localization_lost_during_go(self):
        import time

        def interrupted(*_):
            self.status["localization"]["phase"] = "relocalizing"
            end = time.monotonic() + 2
            while time.monotonic() < end:
                self.t.route_health()
                time.sleep(0.01)
            self.fail("did not detect loss of localization")

        self.t.go.side_effect = interrupted
        with self.assertRaisesRegex(RuntimeError, "Navigation map unavailable"):
            self.runroute()
        self.assertIsNone(self.t.route_health)
        self.assertEqual(1, self.t.go.call_count)

    def test_changed_map_on_arrival_does_not_start_next(self):
        def switched(*_):
            self.t.planned = None
            self.status["generation"] += 1

        self.t.go.side_effect = switched
        with self.assertRaisesRegex(RuntimeError, "changed"):
            self.runroute()
        self.assertEqual(self.t.go.call_count, 1)

    def test_check_only_during_navigation(self):
        self.runroute(False)
        self.t.go.assert_not_called()
        self.assertNotIn("route_health", self.t.__dict__)

    def test_later_invalid_waypoint_prevents_first_send(self):
        self.points.append(("bad", (float("inf"), 2.0, 3.0)))
        with self.assertRaises(ValueError):
            self.runroute()
        self.t.go.assert_not_called()

    def test_private_map_names_and_last_mark_wins(self):
        with (
            TemporaryDirectory() as d,
            patch.object(route, "home", return_value=Path(d)),
            patch.object(route, "state", return_value=self.status),
            patch("builtins.print"),
        ):
            with self.assertRaises(ValueError):
                route.waypoints("../x")
            route.mark("hall", "窗边", [0, 1, 2])  # i18n-ok: saved UTF-8 waypoint
            route.mark("hall", "窗边", [1, 2, 3])  # i18n-ok: saved UTF-8 waypoint
            self.assertEqual(route.waypoints("hall"), {"窗边": (1.0, 2.0, 3.0)})  # i18n-ok: saved UTF-8 waypoint
            self.assertEqual(route.waypoints("other"), {})
            self.assertEqual(
                route.targets_for("hall", ["窗边", "窗边"]), [("窗边", (1.0, 2.0, 3.0))] * 2  # i18n-ok: saved UTF-8 waypoint
            )
            with self.assertRaises(ValueError):
                route.targets_for("hall", ["窗边", "未录入"])  # i18n-ok: saved UTF-8 waypoint

    def test_only_one_active_route(self):
        with TemporaryDirectory() as d, patch.object(route, "home", return_value=Path(d)):
            with route.route_lock(), self.assertRaises(RuntimeError), route.route_lock():
                pass
            with route.route_lock():
                pass


if __name__ == "__main__":
    unittest.main()
