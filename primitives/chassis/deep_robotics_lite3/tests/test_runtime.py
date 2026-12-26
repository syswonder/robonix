# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise the real Robonix handlers with in-memory ROS and backend doubles."""

import asyncio
import json
import math
import os
import sys
import threading
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from lite3_quadruped import main as driver
from lite3_quadruped.config import ConfigError, parse_config


class Twist:
    def __init__(self):
        self.linear = NS(x=0.0, y=0.0, z=0.0)
        self.angular = NS(x=0.0, y=0.0, z=0.0)


def odom(degrees=0):
    half = math.radians(degrees) / 2
    q = NS(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))
    return NS(pose=NS(pose=NS(orientation=q)))


def move(**fields):
    req = driver.chassis_pb2.ExecuteMoveCommand_Request()
    for name, value in fields.items():
        setattr(req.command, name, value)
    return json.loads(driver.move(req).status.data)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.backend = Mock()
        self.backend.name = "simulation"
        self.backend.wait_ready.return_value = True
        self.ros = Mock()
        self.frames = []
        self.sent = threading.Event()
        self.pub = self.ros.create_publisher.return_value
        self.pub.publish.side_effect = self.record
        self.provider = Mock()
        self.provider.create_publisher.return_value = self.pub
        for p in (
            patch.dict(os.environ, {}, clear=True),
            patch.dict(
                sys.modules,
                {
                    "geometry_msgs.msg": NS(Twist=Twist),
                    "nav_msgs.msg": NS(Odometry=object),
                },
            ),
            patch.object(driver, "create_backend", return_value=self.backend),
            patch.object(driver, "lite3_quadruped", self.provider),
            patch.object(driver.RosBackend, "get", return_value=self.ros),
        ):
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(driver.shutdown)

    def record(self, twist):
        self.frames.append((twist.linear.x, twist.angular.z))
        self.sent.set()

    def start(self):
        self.assertIsInstance(driver.init({"backend": "simulation"}), driver.Ok)
        self.assertIsInstance(driver.activate(), driver.Ok)
        driver._on_odom(odom())

    def test_deferred_cleans_up(self):
        self.backend.wait_ready.return_value = False
        driver.init({"backend": "simulation"})
        self.assertIsInstance(driver.activate(), driver.Deferred)
        self.assertIsNone(driver.cmd_vel_pub)
        self.assertIsNone(driver._backend)
        self.backend.shutdown.assert_called_once()
        self.assertEqual(move(linear_x=1)["status"], "error")
        self.assertFalse(self.frames)

    def test_invalid_input(self):
        self.start()
        for key in (
            "linear_x",
            "linear_y",
            "angular_z",
            "rotate_deg",
            "duration_sec",
            "forward_m",
        ):
            for value in (math.inf, -math.inf, math.nan):
                self.assertEqual(move(**{key: value})["status"], "error")
        self.assertEqual(move(duration_sec=-1)["status"], "error")
        for key in (
            "LITE3_QUADRUPED_SPEED_MPS",
            "LITE3_QUADRUPED_ANG_SPEED_RPS",
            "LITE3_QUADRUPED_CMD_DURATION_SEC",
            "LITE3_ROTATE_TOLERANCE_DEG",
        ):
            with patch.dict(os.environ, {key: "nan"}), self.assertRaises(ConfigError):
                parse_config({})
        self.assertFalse(self.frames)

    def test_priority_and_final_stop(self):
        self.start()
        result = move(forward_m=-0.02, rotate_deg=10, linear_x=1)
        self.assertEqual(result["mode"], "forward_m")
        self.assertEqual(self.frames[0], (-0.2, 0.0))
        self.assertEqual(self.frames[-1], (0.0, 0.0))

    def test_shutdown_interrupts_and_rejects_overlap(self):
        self.start()
        result = {}
        thread = threading.Thread(
            target=lambda: result.update(move(linear_x=0.1, duration_sec=20))
        )
        thread.start()
        self.assertTrue(self.sent.wait(1))
        self.assertEqual(move(linear_x=0.2)["status"], "error")
        self.assertFalse(driver.set_posture(NS(posture_name="stand")).success)
        driver.shutdown()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(result["status"], "error")
        self.assertEqual(self.frames[-1], (0.0, 0.0))
        self.ros.node.destroy_publisher.assert_called_once_with(self.pub)
        self.ros.node.destroy_subscription.assert_called_once()
        self.backend.shutdown.assert_called_once()
        self.assertIsNone(driver._odom_yaw)

    def test_deactivate_and_reactivate_require_new_odom(self):
        self.start()
        driver.deactivate()
        self.assertEqual(move(linear_x=0.2)["status"], "error")
        driver.activate()
        self.assertEqual(move(linear_x=0.2)["status"], "error")
        self.assertEqual(self.backend.activate.call_count, 2)
        self.assertFalse(any(x or z for x, z in self.frames))

    def test_invalid_and_stale_odom(self):
        self.start()
        driver._on_odom(odom(math.nan))
        self.assertEqual(move(linear_x=0.1)["status"], "error")
        driver._on_odom(odom())
        with patch.object(
            driver.time, "monotonic", return_value=driver._odom_stamp + 2
        ):
            self.assertEqual(move(linear_x=0.1)["status"], "error")
        self.assertFalse(any(x or z for x, z in self.frames))

    def test_rotation_wraparound(self):
        self.start()
        driver._on_odom(odom(179))
        with patch.object(
            driver._odom_cv, "wait", side_effect=lambda **_: driver._on_odom(odom(-171))
        ):
            result = move(rotate_deg=10)
        self.assertEqual(result["status"], "done")
        self.assertAlmostEqual(result["actual_rotate_deg"], 10)
        self.assertEqual(self.frames[-1], (0.0, 0.0))

    def test_loss_of_odometry_during_motion(self):
        self.start()
        with patch.object(
            driver._odom_cv,
            "wait_for",
            side_effect=lambda *a, **kw: driver._on_odom(odom(math.nan)),
        ):
            result = move(linear_x=0.1, duration_sec=2.0)
        self.assertEqual(result["status"], "error")
        self.assertEqual(self.frames, [(0.1, 0.0), (0.0, 0.0)])

    def test_stop_preempts_motion_in_simulation(self):
        self.start()
        self.backend.set_posture.return_value = True, "accepted"
        result = {}
        thread = threading.Thread(
            target=lambda: result.update(move(linear_x=0.1, duration_sec=20))
        )
        thread.start()
        self.assertTrue(self.sent.wait(1))
        self.assertTrue(driver.set_posture(NS(posture_name="emergency_stop")).success)
        thread.join(1)
        self.assertEqual(result["status"], "error")
        self.assertEqual(self.frames[-1], (0.0, 0.0))

    def test_restart_discards_old_callbacks_and_health(self):
        self.start()
        receive = self.ros.create_subscription.call_args.args[2]
        driver._on_status(
            NS(
                battery_level=80,
                is_charging=True,
                error_state=0,
                basic_state=0,
                gait_state=0,
                motion_state=0,
                task_state=0,
            )
        )
        self.assertTrue(driver._health_state().charging)
        with patch.object(
            driver.time, "monotonic", return_value=driver._status_seen + 6
        ):
            state = driver._health_state()
        self.assertFalse(state.charging)
        self.assertEqual(
            next(r.current_a for r in state.readings if r.name == "body/base/online"), 0
        )
        driver.shutdown()
        driver.init({"backend": "simulation"})
        receive(odom())
        self.assertIsNone(driver._odom_yaw)
        self.assertFalse(driver._health_state().charging)

    def test_initialization_error_releases_partial_resources(self):
        self.backend.activate.side_effect = RuntimeError("init failed")
        with self.assertLogs("lite3", level="ERROR"):
            driver.init({"backend": "simulation"})
            self.assertIsInstance(driver.activate(), driver.Err)
        self.ros.node.destroy_subscription.assert_called_once()
        self.ros.node.destroy_publisher.assert_called_once()
        self.assertIsNone(driver._backend)
        self.backend.shutdown.assert_called_once()

    def test_reactivation_does_not_revive_cancelled_move(self):
        self.start()
        result = {}
        thread = threading.Thread(
            target=lambda: result.update(move(linear_x=0.1, duration_sec=20))
        )
        thread.start()
        self.assertTrue(self.sent.wait(1))
        # The old handler cannot wake up until the new activation is complete.
        with driver._odom_cv:
            driver.deactivate()
            driver.activate()
            driver._on_odom(odom())
            count = len(self.frames)
        thread.join(1)
        self.assertEqual(result["status"], "error")
        self.assertEqual(len(self.frames), count)
        self.assertEqual(self.frames[-1], (0.0, 0.0))

    def test_rotation_timeout_stops(self):
        self.start()
        now = 100.0

        def advance(timeout):
            nonlocal now
            now += timeout
            driver._on_odom(odom())

        with (
            patch.object(driver.time, "monotonic", side_effect=lambda: now),
            patch.object(driver._odom_cv, "wait", side_effect=advance),
        ):
            driver._on_odom(odom())
            result = move(rotate_deg=-10)
        self.assertEqual(result["error"], "rotation timeout")
        self.assertLess(self.frames[0][1], 0.0)
        self.assertEqual(self.frames[-1], (0.0, 0.0))

    def test_failed_reactivation_blocks_motion(self):
        self.start()
        self.backend.verify_activity.side_effect = RuntimeError("bridge unavailable")
        self.assertIsInstance(driver.activate(), driver.Deferred)
        self.assertEqual(move(linear_x=0.2)["status"], "error")
        self.assertFalse(any(x or z for x, z in self.frames))

    def test_clock_reset_during_motion(self):
        driver.init({"backend": "simulation", "use_sim_time": True})
        driver.activate()
        msg = odom()
        msg.header = NS(stamp=NS(sec=5, nanosec=0))
        driver._on_odom(msg)

        def reset(*args, **kwargs):
            msg.header.stamp.sec = 0
            driver._on_odom(msg)

        with patch.object(driver._odom_cv, "wait_for", side_effect=reset):
            self.assertEqual(move(linear_x=0.1, duration_sec=1)["status"], "error")
        self.assertEqual(self.frames, [(0.1, 0.0), (0.0, 0.0)])

    def test_pilot_restricts_posture_names(self):
        self.start()
        for action in ("init", "remote", "zero", "emergency_stop", ""):
            result = asyncio.run(driver.pilot_posture(NS(posture_name=action)))
            self.assertFalse(result.success)
        self.backend.set_posture.assert_not_called()

    def test_pilot_checks_feedback_and_never_retries(self):
        self.start()
        self.backend.name = "hardware"
        self.backend.timeout = 0.5
        self.backend.set_posture.return_value = True, "dispatched"
        for action, confirmed in (("stand", True), ("sit", False)):
            self.backend.confirm_posture.return_value = confirmed, "checked"
            result = asyncio.run(driver.pilot_posture(NS(posture_name=action)))
            self.assertEqual(result.success, confirmed)
            self.backend.set_posture.assert_called_once_with(action)
            self.backend.confirm_posture.assert_called_once_with(action)
            self.backend.reset_mock()

    def test_velocity_stream_blocks_both_postures_until_stop(self):
        self.start()
        self.backend.name = "hardware"
        self.backend.timeout = 0.5
        self.backend.set_posture.return_value = True, "dispatched"
        cmd = Twist()
        cmd.angular.z = 0.1
        driver._on_velocity(cmd)
        for name in ("stand", "sit"):
            self.assertFalse(driver.set_posture(NS(posture_name=name)).success)
        self.backend.set_posture.assert_not_called()
        driver._on_velocity(Twist())
        self.assertTrue(driver.set_posture(NS(posture_name="sit")).success)
        self.backend.set_posture.assert_called_once_with("sit")

    def test_stream_and_move_do_not_overlap(self):
        self.start()
        self.backend.name = "hardware"
        self.backend.timeout = 0.5
        cmd = Twist()
        cmd.linear.x = 0.1
        with driver._odom_cv:
            driver._on_velocity(cmd)
            self.assertEqual(move(linear_x=0.2)["status"], "error")
            driver._on_velocity(Twist())
        self.assertEqual(self.frames, [(0.1, 0.0), (0.0, 0.0)])

    def test_disconnect_cancels_only_current_call(self):
        self.start()
        context = Mock()
        req = driver.chassis_pb2.ExecuteMoveCommand_Request()
        req.command.linear_x = 0.1
        req.command.duration_sec = 30.0
        thread = threading.Thread(target=driver.move, args=(req, context))
        thread.start()
        self.assertTrue(self.sent.wait(1))
        cancel = context.add_callback.call_args.args[0]
        cancel()
        thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(self.frames[-1], (0.0, 0.0))
        count = len(self.frames)
        cancel()
        self.assertEqual(len(self.frames), count)
