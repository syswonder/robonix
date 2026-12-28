from __future__ import annotations

import time
import socket
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from fake_robot import FakeRobot
from nova2_arm.controller import Controller, quaternion_to_euler
from nova2_arm.protocol import ControllerError, Feedback, Transport, parse_reply
from nova2_arm.pick_adapter import PickArm


class MotionTests(unittest.TestCase):
    def test_healthy_v3_motion_connection_is_reused(self):
        self.controller.enable()
        first = self.controller.move_joints([2, -20, 40, 0, 40, 0], 5)
        self.assertEqual(self.controller.motion_status(first["run_id"], 2)["state"], "SUCCEEDED")
        connection = self.controller.dashboard.move.socket_dobot
        second = self.controller.move_joints([4, -20, 40, 0, 40, 0], 5)
        self.assertEqual(self.controller.motion_status(second["run_id"], 2)["state"], "SUCCEEDED")
        self.assertIs(self.controller.dashboard.move.socket_dobot, connection)
        self.assertEqual(self.controller.dashboard.move.connections_opened, 1)

    def test_broken_motion_channel_is_not_reported_ready(self):
        self.controller.enable()
        self.robot.drop_next_motion_ack = True
        with self.assertRaises(ControllerError):
            self.controller.move_joints([3, -20, 40, 0, 40, 0], 5)
        self.controller.stop()
        state = self.controller.state()
        self.assertEqual(state["dashboard_errors"], [])
        self.assertFalse(state["fault"])
        self.assertTrue(state["control_connections"]["motion"]["broken"])
        self.assertIn("JointMovJ", state["control_connections"]["motion"]["last_failure"]["command"])
        measured = PickArm(self.controller).state()
        self.assertFalse(measured["ready"])
        self.assertTrue(any("motion TCP port" in fault for fault in measured["faults"]))
        with self.assertRaisesRegex(ControllerError, "TCP_CHANNEL_UNAVAILABLE"):
            self.controller.move_joints([4, -20, 40, 0, 40, 0], 5)
        self.assertEqual(sum(c.startswith("JointMovJ(") for c in self.robot.commands), 1)

    def test_new_v3_motion_does_not_use_a_stale_idle_socket(self):
        self.controller.enable()
        first = self.controller.move_joints([2, -20, 40, 0, 40, 0], 5)
        self.assertEqual(self.controller.motion_status(first["run_id"], 2)["state"], "SUCCEEDED")
        old_socket = self.controller.dashboard.move.socket_dobot
        old_socket.shutdown(socket.SHUT_RDWR)
        second = self.controller.move_joints([4, -20, 40, 0, 40, 0], 5)
        self.assertEqual(self.controller.motion_status(second["run_id"], 2)["state"], "SUCCEEDED")
        self.assertIsNot(self.controller.dashboard.move.socket_dobot, old_socket)
        self.assertEqual(self.controller.dashboard.move.peer_closures_before_send, 1)
        self.assertEqual(sum(c.startswith("JointMovJ(") for c in self.robot.commands), 2)

    def test_new_motion_connection_does_not_clear_write_failure_latch(self):
        self.controller.enable()
        self.robot.drop_next_motion_ack = True
        with self.assertRaises(ControllerError):
            self.controller.move_joints([3, -20, 40, 0, 40, 0], 5)
        self.controller.stop()
        with self.assertRaises(ControllerError):
            self.controller.move_joints([4, -20, 40, 0, 40, 0], 5)
        self.assertEqual(sum(c.startswith("JointMovJ(") for c in self.robot.commands), 1)

    def test_dropped_read_query_recovers_without_control_commands(self):
        self.controller.enable()
        self.controller.state()
        before = len(self.robot.commands)
        recoveries = self.controller.dashboard.dashboard.read_recoveries
        self.robot.drop_read_replies = 1
        state = self.controller.state()
        self.assertEqual(state["dashboard_errors"], [])
        self.assertEqual(state["dashboard_read_recoveries"], recoveries + 1)
        self.assertEqual(self.robot.commands[before:].count("GetAngle()"), 2)
        self.assertTrue(all(c.startswith(("GetAngle(", "GetPose(", "RobotMode(", "GetErrorID("))
                            for c in self.robot.commands[before:]))
        self.assertTrue(PickArm(self.controller).state()["ready"])

    def test_read_retry_is_bounded_and_later_read_can_recover(self):
        self.robot.drop_read_replies = 2
        before = self.robot.commands.count("RobotMode()")
        with self.assertRaisesRegex(ControllerError, "read failed after bounded reconnect"):
            self.controller.dashboard.call("RobotMode")
        self.assertEqual(self.robot.commands.count("RobotMode()") - before, 2)
        self.assertEqual(self.controller.dashboard.call("RobotMode"), "4")
        self.assertEqual(self.controller.dashboard.dashboard.read_recoveries, 1)

    def test_read_recovery_does_not_clear_unknown_motion_fault(self):
        self.controller.enable()
        self.controller._fault = "Previous command outcome is unknown"
        self.robot.drop_read_replies = 1
        measured = PickArm(self.controller).state()
        self.assertFalse(measured["ready"])
        self.assertIn("Previous command outcome is unknown", measured["faults"])
        with self.assertRaisesRegex(ControllerError, "inspection"):
            self.controller.move_joints([3, -20, 40, 0, 40, 0])
        self.assertFalse(any(c.startswith("JointMovJ(") for c in self.robot.commands))

    def test_optional_arm_enable_skips_already_enabled_robot(self):
        arm = PickArm(self.controller)
        self.assertFalse(arm.state()["enabled"])
        state = arm.enable()
        self.assertTrue(state["enabled"] and state["ready"] and state["stationary"])
        arm.enable()
        self.assertEqual(self.robot.commands.count("EnableRobot()"), 1)
        self.assertFalse(any(c.startswith(("MovL", "JointMovJ")) for c in self.robot.commands))

    def test_non_tcp_dashboard_failure_keeps_feedback_and_reports_not_ready(self):
        self.robot.mode = 6
        until = time.monotonic() + 1
        while self.controller.feedback.snapshot()["mode"] != 6 and time.monotonic() < until:
            time.sleep(.02)
        with patch.object(self.controller.dashboard, "call", side_effect=ControllerError(
                "Dobot error -2: Switch the controller to TCP/IP mode")):
            state = self.controller.state()
            self.assertEqual(state["pose_mm_deg"], self.robot.pose)
            self.assertEqual(state["pose_source"], "feedback_user0_tool0")
            measured = PickArm(self.controller).state()
            self.assertFalse(measured["ready"])
            self.assertEqual(measured["mode"], 6)
            self.assertTrue(any("TCP/IP" in f for f in measured["faults"]))
            self.assertFalse(any(c.startswith(("MovL", "JointMovJ")) for c in self.robot.commands))

    def test_missing_pose_reports_readiness_error_instead_of_key_error(self):
        state = self.controller.state()
        del state["pose_mm_deg"]
        del state["quaternion_xyzw"]
        state["dashboard_errors"] = ["Dobot error -2: TCP/IP mode required"]
        with patch.object(self.controller, "state", return_value=state):
            with self.assertRaisesRegex(ControllerError, "DEVICE_NOT_READY:.*TCP/IP"):
                PickArm(self.controller).state()

    def test_acknowledged_but_unstarted_motion_is_not_reported_as_arrival(self):
        self.controller.enable()
        self.robot.ack_without_motion = True
        run = self.controller.move_pose([110, -200, 500, 180, 0, 90], "MovL", 5)
        result = self.controller.motion_status(run["run_id"], 3)
        self.assertEqual(result["state"], "FAILED", result)
        self.assertEqual(result["error_code"], "MOTION_NOT_STARTED")
        self.assertFalse(result["diagnostics"]["observed_running"])
        self.assertEqual(result["diagnostics"]["last_pose_mm_deg"], self.robot.pose)
        self.assertIn("Stop confirmed", result["message"])
        self.assertEqual(sum(c.startswith("MovL(") for c in self.robot.commands), 1)

    def setUp(self):
        self.robot = FakeRobot()
        self.controller = Controller(self.robot.config)
        self.controller.start()

    def tearDown(self):
        self.controller.close()
        self.robot.close()

    def test_state_enable_disable_no_startup_motion(self):
        self.assertFalse(self.controller.state()["enabled"])
        self.assertFalse(
            any(
                c.startswith(("EnableRobot", "JointMovJ", "MovJ", "MovL"))
                for c in self.robot.commands
            )
        )
        self.assertEqual(self.controller.enable()["mode"], 5)
        self.assertEqual(self.controller.disable()["mode"], 4)

    def test_rejects_motion_when_disabled(self):
        with self.assertRaisesRegex(ControllerError, "enabled, idle"):
            self.controller.move_joints([1, -20, 40, 0, 40, 0])
        self.assertFalse(any(c.startswith("JointMovJ") for c in self.robot.commands))

    def test_disable_remains_available_when_alarm_masks_idle_mode(self):
        self.controller.enable()
        self.robot.error = True
        deadline = time.monotonic() + 1
        while (
            self.controller.feedback.snapshot()["mode"] != 9
            and time.monotonic() < deadline
        ):
            time.sleep(0.02)
        result = self.controller.disable()
        self.assertFalse(result["enabled"])
        self.assertTrue(result["error"])
        self.assertEqual(result["mode"], 9)

    def test_joint_motion_requires_measured_arrival(self):
        self.controller.enable()
        run = self.controller.move_joints([3, -20, 40, 0, 40, 0], 5)
        self.assertEqual(run["state"], "RUNNING")
        with self.assertRaises(ControllerError):
            self.controller.move_joints([4, -20, 40, 0, 40, 0])
        result = self.controller.motion_status(run["run_id"], 2)
        self.assertEqual(result["state"], "SUCCEEDED", result)
        self.assertEqual(self.controller.state()["joints_deg"][0], 3)
        command = next(c for c in self.robot.commands if c.startswith("JointMovJ"))
        self.assertIn("SpeedJ=5,AccJ=10", command)
        self.assertIsNone(result["command_id"])

    def test_enabled_idle_queue_engine_does_not_block_motion(self):
        self.controller.enable()
        packet = self.controller.feedback._sample
        self.assertEqual(int(packet["run_queued_cmd"]), 1)
        self.assertTrue(self.controller.state()["queue_running"])
        run = self.controller.move_joints([1, -20, 40, 0, 40, 0], 2)
        self.assertEqual(
            self.controller.motion_status(run["run_id"], 2)["state"], "SUCCEEDED"
        )
        self.assertTrue(self.controller.stop()["stopped"])

    def test_pose_motion_uses_correct_frame_and_native_v3_format(self):
        self.controller.enable()
        run = self.controller.move_pose([110, -200, 300, 180, 0, 90], "MovL", 5)
        result = self.controller.motion_status(run["run_id"], 2)
        self.assertEqual(result["state"], "SUCCEEDED", result)
        command = next(c for c in self.robot.commands if c.startswith("MovL"))
        self.assertIn("User=0,Tool=0", command)
        self.assertIn("SpeedL=5,AccL=10", command)
        self.assertIn("TCPSpeedEnd()", self.robot.commands)
        self.assertIn("SetArmOrientation(1,1,-1,0)", self.robot.commands)
        self.assertEqual(self.controller.state()["hand_type"], [1, 1, -1, 0])
        self.assertTrue(
            any(
                c.startswith("InverseSolution(") and ",0,0,1,{" in c
                for c in self.robot.commands
            )
        )

    def test_quaternion_motion_and_validation(self):
        self.controller.enable()
        q = Rotation.from_euler("xyz", [20, 30, 40], degrees=True).as_quat().tolist()
        run = self.controller.move_quaternion([110, -200, 300], q, "MovJ", 5)
        self.assertEqual(
            self.controller.motion_status(run["run_id"], 2)["state"], "SUCCEEDED"
        )
        np.testing.assert_allclose(self.robot.pose[3:], [20, 30, 40], atol=1e-5)
        self.assertTrue(any(c.startswith("JointMovJ(") for c in self.robot.commands))
        with self.assertRaises(ValueError):
            self.controller.move_quaternion([1, 2, 3], [0, 0, 0, 0])

    def test_stop_cancels_motion_without_waiting_for_target(self):
        self.controller.enable()
        self.robot.duration = 10
        run = self.controller.move_joints([8, -20, 40, 0, 40, 0])
        self.controller.stop()
        self.assertEqual(
            self.controller.motion_status(run["run_id"])["state"], "CANCELED"
        )
        self.assertTrue(any(c == "ResetRobot()" for c in self.robot.commands))
        self.assertEqual(self.robot.joints[0], 0)

    def test_validation_prevents_bad_commands(self):
        for joints in [[0] * 5, [0, 0, 180, 0, 0, 0], [float("nan")] * 6, [True] * 6]:
            with self.assertRaises(ValueError):
                self.controller.move_joints(joints)
        with self.assertRaises(ValueError):
            self.controller.move_joints([0] * 6, 21)
        with self.assertRaises(ValueError):
            self.controller.move_pose([0] * 6, "servo")
        self.assertFalse(self.robot.commands)

    def test_controller_rejection_is_not_reported_as_success(self):
        self.controller.enable()
        self.robot.reject_next_motion = True
        with self.assertRaises(ControllerError):
            self.controller.move_joints([3, -20, 40, 0, 40, 0])
        self.assertEqual(self.controller.motion_status()["state"], "FAILED")

    def test_lost_ack_is_not_replayed_and_motion_is_locked(self):
        self.controller.enable()
        self.robot.drop_next_motion_ack = True
        with self.assertRaisesRegex(ControllerError, "outcome may be unknown"):
            self.controller.move_joints([3, -20, 40, 0, 40, 0])
        self.assertEqual(self.controller.motion_status()["state"], "UNKNOWN")
        with self.assertRaisesRegex(ControllerError, "inspection"):
            self.controller.move_joints([4, -20, 40, 0, 40, 0])
        self.assertEqual(sum(c.startswith("JointMovJ") for c in self.robot.commands), 1)
        self.controller.stop()

    def test_stale_feedback_fails_motion_and_never_claims_arrival(self):
        self.controller.enable()
        self.robot.duration = 10
        run = self.controller.move_joints([8, -20, 40, 0, 40, 0])
        self.robot.halt_feedback = True
        result = self.controller.motion_status(run["run_id"], 2)
        self.assertEqual(result["state"], "UNKNOWN", result)
        self.assertTrue(any(c == "ResetRobot()" for c in self.robot.commands))

    def test_idle_at_wrong_target_is_failure(self):
        self.controller.enable()
        self.robot.wrong_target = True
        run = self.controller.move_joints([8, -20, 40, 0, 40, 0])
        result = self.controller.motion_status(run["run_id"], 3)
        self.assertEqual(result["state"], "FAILED", result)

    def test_motion_deadline_requests_stop(self):
        self.controller.enable()
        self.controller.config["motion_timeout_s"] = 0.3
        self.robot.duration = 10
        run = self.controller.move_joints([8, -20, 40, 0, 40, 0])
        result = self.controller.motion_status(run["run_id"], 2)
        self.assertEqual(result["state"], "FAILED", result)
        self.assertIn("deadline", result["message"])


class ProtocolTests(unittest.TestCase):
    def test_control_failure_cannot_be_unlocked_by_reads(self):
        transport = Transport("127.0.0.1", 29999, .1)
        with patch.object(transport, "_exchange", side_effect=OSError("lost acknowledgement")) as exchange:
            with self.assertRaisesRegex(ControllerError, "outcome may be unknown"):
                transport.sendRecvMsg("EnableRobot()")
            with self.assertRaisesRegex(ControllerError, "restart the provider"):
                transport.sendRecvMsg("RobotMode()")
            self.assertEqual(exchange.call_count, 1)
        self.assertTrue(transport._broken)
        self.assertEqual(transport.read_recoveries, 0)

    def test_query_does_not_allow_chained_control_command_retries(self):
        for command in ("RobotMode();EnableRobot()", "GetAngle(\nEnableRobot())", "Stop()", "ClearError()", "InverseSolution(0,0,0,0,0,0)"):
            with self.subTest(command=command):
                transport = Transport("127.0.0.1", 29999, .1)
                with patch.object(transport, "_exchange", side_effect=OSError("lost reply")) as exchange:
                    with self.assertRaises(ControllerError):
                        transport.sendRecvMsg(command)
                    self.assertEqual(exchange.call_count, 1)

    def test_read_failure_requires_read_confirmation_before_control(self):
        transport = Transport("127.0.0.1", 29999, .1)
        with patch.object(transport, "_exchange", side_effect=OSError("closed")) as exchange:
            with self.assertRaises(ControllerError):
                transport.sendRecvMsg("RobotMode()")
            self.assertEqual(exchange.call_count, 2)
            with self.assertRaisesRegex(ControllerError, "restart the provider"):
                transport.sendRecvMsg("EnableRobot()")
            self.assertEqual(exchange.call_count, 2)

    def test_v4_read_recovery_preserves_write_failure_latch(self):
        robot = FakeRobot("v4")
        controller = Controller(robot.config)
        try:
            controller.start()
            controller.enable()
            robot.drop_read_replies = 1
            self.assertEqual(controller.state()["dashboard_errors"], [])
            robot.drop_next_motion_ack = True
            with self.assertRaisesRegex(ControllerError, "outcome may be unknown"):
                controller.move_joints([5, -20, 40, 0, 40, 0], 5)
            before = len(robot.commands)
            state = controller.state()
            self.assertTrue(state["dashboard_errors"])
            self.assertEqual(len(robot.commands), before)
            self.assertEqual(sum(c.startswith("MovJ(") for c in robot.commands), 1)
        finally:
            controller.close()
            robot.close()

    def test_replies_and_orientation(self):
        self.assertEqual(parse_reply("0,{1,2,3},GetAngle();"), "1,2,3")
        self.assertEqual(parse_reply("0,{42},MovJ(joint={1,2,3,4,5,6});"), "42")
        with self.assertRaisesRegex(ControllerError, "TCP/IP mode"):
            parse_reply("-2,{not tcp mode},RobotMode();")
        with self.assertRaises(ControllerError):
            parse_reply("garbage")
        q = Rotation.from_euler("xyz", [10, 20, 30], degrees=True).as_quat().tolist()
        np.testing.assert_allclose(quaternion_to_euler(q), [10, 20, 30], atol=1e-9)
        with self.assertRaisesRegex(ValueError, "singularity"):
            quaternion_to_euler(
                Rotation.from_euler("xyz", [0, 90, 0], degrees=True).as_quat().tolist()
            )

    def test_v4_joint_motion_matches_command_id(self):
        robot = FakeRobot("v4")
        c = Controller(robot.config)
        try:
            c.start()
            c.enable()
            run = c.move_joints([5, -20, 40, 0, 40, 0], 5)
            result = c.motion_status(run["run_id"], 2)
            self.assertEqual(result["state"], "SUCCEEDED", result)
            self.assertEqual(result["command_id"], 1)
            self.assertTrue(any(c.startswith("MovJ(joint={") for c in robot.commands))
        finally:
            c.close()
            robot.close()

    def test_invalid_feedback_layout_is_rejected(self):
        robot = FakeRobot()
        robot.bad_feedback = True
        f = Feedback("127.0.0.1", robot.feedback.server_address[1], 0.15, "v3")
        try:
            with self.assertRaises(ControllerError):
                f.start()
        finally:
            f.close()
            robot.close()


if __name__ == "__main__":
    unittest.main()
