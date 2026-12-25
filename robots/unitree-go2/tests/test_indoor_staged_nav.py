"""Exercise the phase sequence without ROS initialization, publishers, or a robot."""

import os
import sys
import unittest
from contextlib import ExitStack
from pathlib import Path
from threading import Event
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy/indoor"))
import staged_nav as stage

sys.path.pop(0)


class ClassicReadback(unittest.TestCase):
    def setUp(self):
        self.now = 5.0
        clock = patch.object(stage, "monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.c = stage.Chassis.__new__(stage.Chassis)
        self.c.classic_client = Mock()
        self.c.classic_type = Mock()
        self.send = self.c.classic_client.call_async
        self.send.return_value.result.return_value = NS(success=True, message="1")
        self.log = Mock()

    def feed(self, steps):
        steps = iter(steps)

        def tick():
            self.now += 0.1
            report = next(steps, None)
            if report:
                epoch, marker, mode = report
                self.c.status_cb(NS(data=(
                    f"DISARMED: idle; opaque_state_marker={marker}; "
                    f"classic_epoch={epoch}; classic_walk={mode}"
                )))

        return tick

    def test_ready_marker_skips_rpc(self):
        self.c.prepare_classic(self.feed([(0, 2010, "ready")]), self.log)
        self.send.assert_not_called()
        self.assertFalse(self.log.call_args.kwargs["requested"])

    def test_select_waits_for_new_epoch_and_stationary_readback(self):
        tick = self.feed([
            (0, 100, "waiting"), (0, 100, "selectable"), (0, 2010, "ready"),
            (1, 100, "selectable"), (1, 2010, "waiting"), (1, 2010, "ready"),
        ])
        self.c.prepare_classic(tick, self.log)
        self.send.assert_called_once()
        self.assertEqual([c.args[0] for c in self.log.call_args_list],
                         ["classic_request", "classic_ack", "classic_ready"])
        self.assertEqual(self.log.call_args.kwargs["elapsed_s"], 0.6)

    def test_first_disarmed_report_can_precede_the_100(self):
        tick = self.feed([
            (4, 100, "selectable"), (5, 2010, "ready"),
            (5, 100, "selectable"), (6, 2010, "ready"),
        ])
        self.send.return_value.result.return_value.message = "6"
        self.c.prepare_classic(tick, self.log, release="5")
        self.send.assert_called_once()
        self.assertEqual(self.log.call_args.kwargs["phase"], "arrival")

    def test_retained_mode_requires_a_later_report(self):
        self.c.prepare_classic(self.feed([(5, 2010, "ready")] * 4), self.log, release="5")
        self.send.assert_not_called()
        self.assertGreaterEqual(self.log.call_args.kwargs["elapsed_s"], 0.25)

    def test_ack_does_not_substitute_for_feedback_or_repeat_request(self):
        tick = self.feed([(0, 100, "selectable")] + [(1, 100, "selectable")] * 30)
        with self.assertRaises(TimeoutError):
            self.c.prepare_classic(tick, self.log)
        self.send.assert_called_once()
        self.assertEqual(self.log.call_args.args[0], "classic_ack")

    def test_lost_reply_and_stop_during_selection_cannot_reissue_or_arm(self):
        self.send.return_value.done.return_value = False
        with self.assertRaisesRegex(TimeoutError, "回执"):  # i18n-ok: Mandarin motion status
            self.c.prepare_classic(self.feed([(0, 100, "selectable")] * 30), self.log)
        self.send.assert_called_once()
        self.send.reset_mock()
        initial = self.feed([(0, 100, "selectable")])

        def cancel():
            if self.send.called:
                raise stage.EndSession("operator stop")
            initial()

        with self.assertRaises(stage.EndSession):
            self.c.prepare_classic(cancel, self.log)
        self.send.assert_called_once()
        self.assertEqual(self.log.call_args.args[0], "classic_request")

    def test_no_request_on_stale_status_session_change_or_stop(self):
        for marker in [999, 2010]:
            with self.subTest(marker=marker), self.assertRaises(RuntimeError):
                self.c.prepare_classic(self.feed([(3, marker, "waiting")]), self.log)
        with self.assertRaises(RuntimeError):
            self.c.prepare_classic(self.feed([(4, 100, "selectable")]), self.log, release="3")
        with self.assertRaises(stage.EndSession):
            self.c.prepare_classic(Mock(side_effect=stage.EndSession), self.log)
        self.send.assert_not_called()

    def test_rejection_and_mismatched_epoch_fail_immediately(self):
        for success, message in [(False, "denied"), (True, "0"), (True, "5")]:
            self.send.return_value.result.return_value = NS(success=success, message=message)
            with self.subTest(reply=message), self.assertRaises(RuntimeError):
                self.c.prepare_classic(self.feed([(0, 100, "selectable")]), self.log)
        self.assertEqual(self.send.call_count, 3)


class Stages(unittest.TestCase):
    def trial(self):
        t = stage.Trial.__new__(stage.Trial)
        t.args = NS(leg_timeout=10, idle_timeout=1)
        t.armed = t.own_arm = False
        t.stop = Event()
        t.stdin_fd = None
        t.buffer = b""
        t.reason = ""
        t.number, t.planned, t.run_id = 1, [1.0, 2.0, 0.5], ""
        t.spin, t.log = Mock(), Mock()
        t.chassis = Mock(status="DISARMED: opaque_state_marker=2010;")

        def arm(value, tick):
            t.chassis.status = ("ARMED" if value else "DISARMED") + ": opaque_state_marker=2010;"
            return "ok"

        t.chassis.set_arm.side_effect = arm
        t.node = Mock()
        t.node.get_clock().now().to_msg.return_value = NS(sec=1, nanosec=0)
        t.rpc = Mock()
        t.rpc.start.return_value = NS(accepted=True, run_id="owned", detail="")
        t.rpc.read.side_effect = [
            NS(known=False, state="FAILED", detail="no previous goal"),
            NS(known=True, state="SUCCEEDED", detail="arrived"),
        ]
        t.rpc.cancel.return_value = NS(accepted=True, detail="ok")
        # Normal cases use completed unary gRPC futures.
        from concurrent.futures import Future

        def reply(op, *a, **kw):
            f = Future()
            f.set_result(op(*a, **kw))
            return f

        for op in (t.rpc.read, t.rpc.start):
            op.future.side_effect = lambda *a, _op=op, **kw: reply(_op, *a, **kw)
        return t

    def test_budget_tracks_length_speed_and_number_of_intermediate_goals(self):
        self.assertEqual(stage.timeout_seconds(1.0, 0.15), 90)
        self.assertEqual(stage.timeout_seconds(96.0, 0.15, 2), 1094)
        self.assertGreater(stage.timeout_seconds(96.0, 0.1), stage.timeout_seconds(96.0, 0.15))
        self.assertGreater(stage.timeout_seconds(1000.0, 0.15), 3600)
        for distance, speed in ((-1, 0.1), (0.2, 0), (float("inf"), 0.2), (5, float("nan"))):
            with self.assertRaises(ValueError):
                stage.timeout_seconds(distance, speed)

    def test_timeout_override_does_not_need_speed_rpc(self):
        t = self.trial()
        self.assertEqual(t.budget(3), 10)
        t.rpc.speed.future.assert_not_called()

    def test_live_speed_limit_and_transient_unavailability(self):
        t = self.trial()
        t.args.leg_timeout = None
        t.distance_m = 50
        t.rpc.transport_error = ConnectionError
        t.checked_rpc = Mock(side_effect=[
            NS(available=True, effective_linear_speed_mps=0.08),
            NS(available=False),
            NS(available=True, effective_linear_speed_mps=float("nan")),
            ConnectionError("offline"),
            stage.EndSession("operator"),
        ])
        self.assertEqual(t.budget(1), stage.timeout_seconds(50, 0.08, 1))
        for _ in range(3):
            self.assertEqual(t.budget(0), stage.timeout_seconds(50, 0.15))
        with self.assertRaises(stage.EndSession):
            t.budget(0)

    def test_through_one_request_includes_both_vias_and_end_in_map_frame(self):
        t = self.trial()
        t.via = [(0.1, 0.3, 1.5), (0.6, 0.8, 0.0)]
        request = t.rpc.pb.NavigateThroughPoses_Request.return_value
        poses = [Mock(), Mock(), Mock()]
        request.poses.add.side_effect = poses
        through = t.rpc.through.return_value
        through.future.return_value.result.return_value = NS(accepted=True, run_id="owned")
        t.go(1, ExitStack())
        t.rpc.start.future.assert_not_called()
        through.future.assert_called_once_with(request, timeout=3)
        self.assertEqual([p.header.frame_id for p in poses], ["map"] * 3)
        self.assertEqual([p.pose.position.x for p in poses], [0.1, 0.6, 1.0])
        self.assertEqual([p.pose.position.y for p in poses], [0.3, 0.8, 2.0])
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()

    def test_through_never_falls_back_to_skipping_a_via(self):
        t = self.trial()
        t.via = [(0.5, 0.4, 1.0)]
        t.rpc.through.side_effect = RuntimeError("missing through capability")
        with self.assertRaisesRegex(RuntimeError, "missing through"):
            t.go(1, ExitStack())
        t.rpc.start.future.assert_not_called()
        t.chassis.set_arm.assert_not_called()

    def test_unconfirmed_mode_never_arms_or_dispatches(self):
        t = self.trial()
        t.chassis.status = "DISARMED: idle; opaque_state_marker=100; classic_epoch=0"
        t.chassis.prepare_classic.side_effect = TimeoutError("no feedback")
        with self.assertRaisesRegex(RuntimeError, "未下发行走目标"):  # i18n-ok: Mandarin motion status
            t.go(1, ExitStack())
        self.assertEqual(t.cleanup(), [])
        t.chassis.set_arm.assert_not_called()
        t.rpc.start.future.assert_not_called()

    def test_restore_requires_arrival_release_and_no_cancel(self):
        for complete, clean, cancel in [
            (False, True, False), (True, False, False), (True, True, True), (True, True, False),
        ]:
            with self.subTest(complete=complete, clean=clean, cancel=cancel):
                t = self.trial()
                t.armed = t.own_arm = True
                t.chassis.set_arm.side_effect = None
                t.chassis.set_arm.return_value = "ok; classic_release=8" if clean else "ok"
                if cancel:
                    t.stop.set()
                self.assertEqual(t.cleanup(completed=complete), [])
                self.assertFalse(t.armed)
                if complete and clean and not cancel:
                    t.chassis.prepare_classic.assert_called_once_with(t.tick, t.log, release="8")
                else:
                    t.chassis.prepare_classic.assert_not_called()

    def test_unconfirmed_after_arrival_is_reported_without_a_second_arm(self):
        t = self.trial()
        t.armed = t.own_arm = True
        t.chassis.set_arm.side_effect = None
        t.chassis.set_arm.return_value = "ok; classic_release=5"
        t.chassis.prepare_classic.side_effect = TimeoutError("no 2010")
        self.assertEqual(t.cleanup(completed=True), [])
        t.chassis.set_arm.assert_called_once_with(False, t.spin)
        t.log.assert_any_call("classic_unconfirmed", phase="arrival", reason="no 2010")

    def test_success_holds_same_arm_for_next_stage(self):
        t = self.trial()
        t.chassis.status += " classic_epoch=0; classic_walk=ready"
        t.go(1, ExitStack())
        self.assertTrue(t.armed)
        self.assertEqual(t.run_id, "")
        self.assertIsNone(t.planned)
        t.number, t.planned = 2, [2.0, 2.0, 0.3]
        t.rpc.read.side_effect = [
            NS(known=True, state="SUCCEEDED"),
            NS(known=True, state="SUCCEEDED", detail="arrived"),
        ]
        t.go(2, ExitStack())
        self.assertEqual(t.chassis.set_arm.call_count, 1)
        t.chassis.prepare_classic.assert_called_once_with(t.tick, t.log)
        self.assertEqual(t.cleanup(), [])
        self.assertEqual(t.chassis.set_arm.call_args.args[0], False)
        t.rpc.cancel.assert_not_called()

    def test_stop_always_disarms_then_cancels_owned_goal(self):
        for reason in ("SIGTERM", "stdin closed", "operator stop"):
            with self.subTest(reason=reason):
                t = self.trial()

                def accepted(*args, **kwargs):
                    t.interrupt(reason)
                    return NS(accepted=True, run_id="owned", detail="")

                t.rpc.start.side_effect = accepted
                with self.assertRaisesRegex(stage.EndSession, reason):
                    t.go(1, ExitStack())
                manager = Mock()
                manager.attach_mock(t.chassis.set_arm, "arm")
                manager.attach_mock(t.rpc.cancel, "cancel")
                self.assertEqual(t.cleanup(), [])
                self.assertEqual([c[0] for c in manager.mock_calls], ["arm", "cancel"])
                t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="owned")

    def test_stop_before_late_start_reply(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()

        def wait_for_start(*a, **kw):
            t.interrupt("operator stop")
            return f

        t.rpc.start.future.side_effect = wait_for_start
        with self.assertRaisesRegex(stage.EndSession, "operator stop"):
            t.go(1, ExitStack())
        self.assertFalse(f.cancelled())
        arm = t.chassis.set_arm.side_effect

        def resolve_on_disarm(flag, tick):
            self.assertFalse(flag)
            f.set_result(NS(accepted=True, run_id="later"))
            return arm(flag, tick)

        t.chassis.set_arm.side_effect = resolve_on_disarm
        self.assertEqual(t.cleanup(), [])
        t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="later")

    def test_stop_before_refusal_has_no_goal_to_cancel(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()

        def wait_for_start(*a, **kw):
            t.interrupt("stop")
            return f

        t.rpc.start.future.side_effect = wait_for_start
        with self.assertRaisesRegex(stage.EndSession, "stop"):
            t.go(1, ExitStack())
        f.set_result(NS(accepted=False, run_id=""))
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()

    def test_failed_late_reply_reports_uncertainty_without_canceling_others(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()
        f.set_exception(TimeoutError("timeout"))
        t.own_arm = True
        t.pending_start = f
        errors = t.cleanup()
        self.assertIn("unknown", errors[0])
        t.rpc.cancel.assert_not_called()
        self.assertEqual(t.chassis.set_arm.call_args.args[0], False)

    def test_pending_status_aborted_on_loss_of_control(self):
        from concurrent.futures import Future

        t = self.trial()
        f = Future()

        def delayed(req, timeout):
            if not t.armed:
                ok = Future()
                ok.set_result(NS(known=False, state="UNKNOWN"))
                return ok
            t.route_health = Mock(side_effect=RuntimeError("map changed"))
            return f

        t.rpc.read.future.side_effect = delayed
        with self.assertRaisesRegex(RuntimeError, "map changed"):
            t.go(1, ExitStack())
        self.assertTrue(f.cancelled())
        self.assertEqual(t.cleanup(), [])
        t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="owned")

    def test_terminal_failure_exits_disarms(self):
        t = self.trial()
        t.rpc.read.side_effect = [
            NS(known=False, state="FAILED"),
            NS(known=True, state="FAILED", detail="blocked"),
        ]
        with self.assertRaisesRegex(RuntimeError, "FAILED"):
            t.go(1, ExitStack())
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()

    def test_plan_only_or_stale_number_cannot_arm(self):
        t = self.trial()
        t.go(2, ExitStack())
        t.chassis.set_arm.assert_not_called()
        t.chassis = None
        t.go(1, ExitStack())
        t.rpc.start.assert_not_called()

    def test_existing_run_refuses_without_disarming_other_owner(self):
        t = self.trial()
        t.rpc.read.side_effect = [NS(known=True, state="RUNNING", detail="active")]
        with self.assertRaisesRegex(RuntimeError, "Another navigation run"):
            t.go(1, ExitStack())
        self.assertEqual(t.cleanup(), [])
        t.rpc.cancel.assert_not_called()
        t.chassis.set_arm.assert_not_called()

    def test_disarm_failure_still_cancels(self):
        t = self.trial()
        t.own_arm = True
        t.run_id = "owned"
        t.chassis.set_arm.side_effect = RuntimeError("transport failure")
        self.assertTrue(t.cleanup())
        t.rpc.cancel.assert_called_once()

    def test_input_eof_and_stop(self):
        for text, reason in ((b"", "stdin closed"), (b"stop\n", "operator stop")):
            t = self.trial()
            reader, writer = os.pipe()
            self.addCleanup(os.close, reader)
            t.stdin_fd = reader
            os.write(writer, text)
            os.close(writer)
            with self.assertRaisesRegex(stage.EndSession, reason):
                t.tick()

    def test_unknown_or_wrong_status_never_completes(self):
        for result in (
            NS(known=False, state="SUCCEEDED", detail=""),
            NS(known=True, state="SUCCEEDED", run_id="other", detail=""),
        ):
            t = self.trial()
            t.rpc.read.side_effect = [NS(known=False), result]
            with self.assertRaises(RuntimeError):
                t.go(1, ExitStack())
            self.assertEqual(t.cleanup(), [])
            t.rpc.pb.CancelNavigation_Request.assert_called_once_with(run_id="owned")

    def test_failed_plan_expires_previous_goal(self):
        t = self.trial()
        t.planner = Mock()
        t.planner.server_is_ready.return_value = False
        t.plan([1.0, 2.0, 0.0])
        self.assertIsNone(t.planned)
        t.go(1, ExitStack())
        t.chassis.set_arm.assert_not_called()

    def test_classic_gait_change_or_lost_status_triggers_exit(self):
        c = stage.Chassis.__new__(stage.Chassis)
        c.seen = stage.monotonic()
        c.status = "ARMED: armed; opaque_state_marker=100;"
        with self.assertRaisesRegex(RuntimeError, "gait"):
            c.check("ARMED")
        c.seen -= 3
        c.status = "ARMED: armed; opaque_state_marker=2010;"
        with self.assertRaisesRegex(RuntimeError, "stale"):
            c.check("ARMED")


if __name__ == "__main__":
    unittest.main(verbosity=2)
