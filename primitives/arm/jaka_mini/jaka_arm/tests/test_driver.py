# SPDX-License-Identifier: Apache-2.0
# -*- coding: utf-8 -*-
"""Unit tests for JakaDriver against a FakeRC stub (no hardware required)."""
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

import numpy as np

# Stub the vendor SDK modules so importing jaka_arm.driver does not require the
# platform-specific jaka_sdk binaries to be present in the checkout.
sys.modules["jaka_arm.jaka_sdk"] = types.ModuleType("jaka_arm.jaka_sdk")
_fake_jkrc = types.ModuleType("jkrc")
_fake_jkrc.RC = object
sys.modules["jkrc"] = _fake_jkrc

from jaka_arm.driver import JakaDriver, ABS


class FakeRC:
    """Minimal jkrc.RC stand-in: record calls, echo targets as feedback."""

    def __init__(self, joints=None, tcp=None):
        self.joints = list(joints) if joints else [0.0] * 6
        self.tcp = tcp or ((0.5, 0.0, 0.3), (0.0, 3.14159, 0.0))
        self.joint_move_calls = []
        self.linear_move_calls = []
        self.ik_calls = []
        self.enable_calls = 0
        self.abort_calls = 0
        # [errcode, inpos, powered_on, enabled, rapidrate,
        #  protective_stop, emergency_stop]
        self.robot_status = (0, [0, 1, 1, 1, 0.0, 0, 0])
        self.estop = False

    def get_actual_joint_position(self):
        return (0, list(self.joints))

    def get_actual_tcp_position(self):
        (x, y, z), (rx, ry, rz) = self.tcp
        return (0, [x * 1000.0, y * 1000.0, z * 1000.0, rx, ry, rz])

    def joint_move(self, rad, abs_flag, is_block, speed):
        self.joint_move_calls.append((list(rad), abs_flag, is_block, speed))
        self.joints = list(rad)
        return (0,)

    def linear_move(self, pose, abs_flag, is_block, speed):
        self.linear_move_calls.append((list(pose), abs_flag, is_block, speed))
        self.tcp = ((pose[0] / 1000.0, pose[1] / 1000.0, pose[2] / 1000.0),
                    (pose[3], pose[4], pose[5]))
        return (0,)

    def kine_inverse(self, ref_rad, pose):
        self.ik_calls.append((list(ref_rad), list(pose)))
        return (0, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def enable_robot(self):
        self.enable_calls += 1
        self.robot_status = (0, [0, 1, 1, 1, 0.0, 0, 0])
        return (0,)

    def motion_abort(self):
        self.abort_calls += 1
        return (0,)

    def get_robot_status(self):
        if self.robot_status is None:
            return (1,)
        return self.robot_status

    def is_in_estop(self):
        return (0, self.estop)


def make_driver(fake_rc):
    d = JakaDriver(ip="127.0.0.1")
    d._rc = fake_rc
    d._connected = True
    return d


class TestJointLimits(unittest.TestCase):
    def test_out_of_limit_rejected(self):
        rc = FakeRC()
        d = make_driver(rc)
        target = [0.0, np.radians(200.0), 0.0, 0.0, 0.0, 0.0]  # j2 > 125
        self.assertFalse(d.move_joints_rad(target))
        self.assertEqual(rc.joint_move_calls, [])

    def test_in_limit_accepted(self):
        rc = FakeRC()
        d = make_driver(rc)
        target = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.assertTrue(d.move_joints_rad(target))
        self.assertEqual(len(rc.joint_move_calls), 1)
        rad, abs_flag, is_block, speed = rc.joint_move_calls[0]
        self.assertEqual(rad, target)
        self.assertEqual(abs_flag, ABS)
        self.assertFalse(is_block)  # non-blocking; wait is poll-based
        self.assertGreater(speed, 0)

    def test_wrist_flip(self):
        flipped = JakaDriver._wrist_flip([10.0, 20.0, 30.0, 40.0, 50.0, 60.0])
        self.assertEqual(flipped, [10.0, 20.0, 30.0, -140.0, -50.0, 240.0])


class TestMovePose(unittest.TestCase):
    def test_linear_path_when_not_singular(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        d = make_driver(rc)
        self.assertTrue(d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0]))
        self.assertEqual(len(rc.linear_move_calls), 1)
        pose, abs_flag, is_block, speed = rc.linear_move_calls[0]
        self.assertEqual(pose[:3], [300.0, 0.0, 200.0])
        self.assertEqual(pose[3:], [0.0, 0.0, 0.0])
        self.assertEqual(abs_flag, ABS)
        self.assertFalse(is_block)
        self.assertGreater(speed, 0)

    def test_singular_start_falls_back_to_ik(self):
        # j5 = 0 (home): Cartesian planner cannot start, must use IK + joints
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        d = make_driver(rc)
        self.assertTrue(d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0]))
        self.assertEqual(rc.linear_move_calls, [])
        self.assertEqual(len(rc.ik_calls), 1)
        self.assertEqual(len(rc.joint_move_calls), 1)
        for actual, expected in zip(rc.joint_move_calls[0][0],
                                    [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], strict=True):
            self.assertAlmostEqual(actual, expected, places=9)

    def test_linear_path_does_not_fall_back_to_ik(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        rc.linear_move = lambda *args, **kwargs: (1,)
        d = make_driver(rc)
        self.assertFalse(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="linear")
        )
        self.assertEqual(rc.ik_calls, [])
        self.assertEqual(rc.joint_move_calls, [])

    def test_linear_path_rejected_near_singularity(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        d = make_driver(rc)
        self.assertFalse(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="linear")
        )
        self.assertEqual(rc.linear_move_calls, [])
        self.assertEqual(rc.ik_calls, [])
        self.assertEqual(rc.joint_move_calls, [])

    def test_free_path_skips_linear_move(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        d = make_driver(rc)
        self.assertTrue(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="free")
        )
        self.assertEqual(rc.linear_move_calls, [])
        self.assertEqual(len(rc.ik_calls), 1)
        self.assertEqual(len(rc.joint_move_calls), 1)

    def test_invalid_path_rejected(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(60.0), 0.0])
        d = make_driver(rc)
        with self.assertRaises(ValueError):
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="joint")

    def test_linear_path_allows_j5_near_limit_away_from_singularity(self):
        # j5=-116.8 deg is near the -120 deg soft limit but far from the 0 deg
        # wrist singularity; the controller owns the limit decision.
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, np.radians(-116.8), 0.0])
        d = make_driver(rc)
        self.assertTrue(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="linear")
        )
        self.assertEqual(len(rc.linear_move_calls), 1)
        self.assertEqual(d.last_error, "")

    def test_linear_path_singularity_reason_is_reported(self):
        rc = FakeRC(joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        d = make_driver(rc)
        self.assertFalse(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="linear")
        )
        self.assertIn("singularity", d.last_error)


class TestArrivalVerification(unittest.TestCase):
    def test_wait_pose_waits_for_stationary_joints_and_inpos(self):
        class SettlingRC(FakeRC):
            def __init__(self):
                super().__init__(joints=[0.0] * 6)
                self.joint_reads = 0

            def get_actual_tcp_position(self):
                return (0, [300.0, 0.0, 200.0, 0.0, 0.0, 0.0])

            def get_actual_joint_position(self):
                self.joint_reads += 1
                if self.joint_reads <= 2:
                    self.joints = [0.01 * self.joint_reads, 0, 0, 0, 0, 0]
                else:
                    self.joints = [0.02, 0, 0, 0, 0, 0]
                return (0, list(self.joints))

            def get_robot_status(self):
                inpos = 1 if self.joint_reads >= 4 else 0
                return (0, [0, inpos, 1, 1, 0.0, 0, 0])

        rc = SettlingRC()
        d = make_driver(rc)
        d._move_timeout_s = 2.0
        self.assertTrue(
            d._wait_pose_reached((0.3, 0.0, 0.2), (0.0, 0.0, 0.0))
        )
        self.assertGreaterEqual(rc.joint_reads, 4)

    def test_wait_pose_waits_for_orientation_tolerance(self):
        class RotatingRC(FakeRC):
            def __init__(self):
                super().__init__(joints=[0.0] * 6)
                self.tcp_reads = 0

            def get_actual_tcp_position(self):
                self.tcp_reads += 1
                yaw = np.radians(5.0 if self.tcp_reads < 3 else 0.5)
                return (0, [300.0, 0.0, 200.0, 0.0, 0.0, yaw])

        rc = RotatingRC()
        d = make_driver(rc)
        d._move_timeout_s = 2.0
        self.assertTrue(
            d._wait_pose_reached((0.3, 0.0, 0.2), (0.0, 0.0, 0.0))
        )
        self.assertGreaterEqual(rc.tcp_reads, 3)


class TestMotionSerialization(unittest.TestCase):
    def test_concurrent_moves_are_serialized(self):
        class BlockingRC(FakeRC):
            def __init__(self):
                super().__init__()
                self.first_started = threading.Event()
                self.release_first = threading.Event()
                self.calls = 0

            def joint_move(self, rad, abs_flag, is_block, speed):
                self.calls += 1
                if self.calls == 1:
                    self.first_started.set()
                    self.release_first.wait(timeout=2.0)
                self.joints = list(rad)
                return (0,)

        rc = BlockingRC()
        d = make_driver(rc)
        t1 = threading.Thread(
            target=d.move_joints_rad, args=([0.1, 0.0, 0.0, 0.0, 0.0, 0.0],)
        )
        t1.start()
        self.assertTrue(rc.first_started.wait(timeout=1.0))
        t2 = threading.Thread(
            target=d.move_joints_rad, args=([0.2, 0.0, 0.0, 0.0, 0.0, 0.0],)
        )
        t2.start()
        time.sleep(0.05)
        self.assertEqual(rc.calls, 1)  # second move must wait for the first
        rc.release_first.set()
        t1.join(timeout=2.0)
        t2.join(timeout=2.0)
        self.assertEqual(rc.calls, 2)

    def test_stop_motion_aborts_wait(self):
        class StuckRC(FakeRC):
            def joint_move(self, rad, abs_flag, is_block, speed):
                self.joint_move_calls.append((list(rad), abs_flag, is_block, speed))
                return (0,)  # accepted but joints never move

        rc = StuckRC()
        d = make_driver(rc)
        d._move_timeout_s = 5.0
        results = []
        t = threading.Thread(
            target=lambda: results.append(
                d.move_joints_rad([0.1, 0.0, 0.0, 0.0, 0.0, 0.0])
            )
        )
        t.start()
        time.sleep(0.05)
        start = time.monotonic()
        d.stop_motion()
        t.join(timeout=1.0)
        self.assertFalse(t.is_alive())
        self.assertEqual(results, [False])
        self.assertLess(time.monotonic() - start, 1.0)
        self.assertEqual(rc.abort_calls, 1)


class TestRobotStatus(unittest.TestCase):
    def test_enabled_is_queried_not_cached(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = (0, [0, 1, 1, 0, 0.0, 0, 0])
        self.assertIs(d.is_enabled(), False)
        rc.robot_status = (0, [0, 1, 1, 1, 0.0, 0, 0])
        self.assertIs(d.is_enabled(), True)

    def test_enabled_uses_enabled_field_not_inpos(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = (0, [0, 0, 1, 1, 0.0, 0, 0])  # inpos=0, enabled=1
        self.assertIs(d.is_enabled(), True)

    def test_protective_stop_reported_as_fault(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = (0, [0, 1, 1, 1, 0.0, 1, 0])
        enabled, faults = d.get_robot_status()
        self.assertTrue(enabled)
        self.assertIn("protective stop", faults)

    def test_status_query_failure_is_unknown(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.robot_status = None
        self.assertIsNone(d.is_enabled())

    def test_estop_reported_as_fault(self):
        rc = FakeRC()
        d = make_driver(rc)
        rc.estop = True
        enabled, faults = d.get_robot_status()
        self.assertTrue(enabled)
        self.assertIn("emergency stop", faults)

    def test_enable_once_issues_request(self):
        rc = FakeRC()
        rc.robot_status = (0, [0, 1, 1, 0, 0.0, 0, 0])
        d = make_driver(rc)
        self.assertFalse(d.is_enabled())
        self.assertTrue(d.enable_once())
        self.assertEqual(rc.enable_calls, 1)
        self.assertTrue(d.is_enabled())


class FakeConnectRC:
    """Minimal controller session stub recording connect-time SDK calls."""

    def __init__(self, extio_running=False):
        self.extio_running = bool(extio_running)
        self.calls = []
        self.login_args = None
        self.enable_calls = 0

    def login(self, *args):
        self.login_args = args
        self.calls.append("login")
        return (0,)

    def power_on(self):
        self.calls.append("power_on")
        return (0,)

    def is_extio_running(self):
        self.calls.append("is_extio_running")
        return (0, 1 if self.extio_running else 0)

    def enable_robot(self):
        self.enable_calls += 1
        self.calls.append("enable_robot")
        return (0,)


class TestConnect(unittest.TestCase):
    def _connect(self, rc, **kwargs):
        with patch("jaka_arm.driver.jkrc.RC", return_value=rc), patch(
            "jaka_arm.driver.time.sleep", lambda *_: None
        ):
            driver = JakaDriver(ip="127.0.0.1", **kwargs)
            driver.connect()
        return driver

    def test_legacy_login_when_sdk_password_empty(self):
        rc = FakeConnectRC()
        driver = self._connect(rc, extio_autostart=True)
        self.assertTrue(driver._connected)
        self.assertEqual(rc.login_args, ())
        self.assertEqual(rc.calls, ["login", "power_on", "enable_robot"])
        self.assertEqual(rc.enable_calls, 1)

    def test_grpc_login_with_sdk_password(self):
        rc = FakeConnectRC(extio_running=True)
        driver = self._connect(
            rc,
            sdk_user="user", sdk_password="secret", extio_autostart=True,
        )
        self.assertTrue(driver._connected)
        self.assertEqual(rc.login_args, (1, "user", "secret"))
        self.assertEqual(
            rc.calls,
            ["login", "power_on", "is_extio_running", "enable_robot"],
        )

    def test_extio_not_probed_when_autostart_disabled(self):
        rc = FakeConnectRC(extio_running=False)
        self._connect(rc, sdk_password="secret", extio_autostart=False)
        self.assertEqual(rc.login_args, (1, "jaka_sdk", "secret"))
        self.assertEqual(rc.calls, ["login", "power_on", "enable_robot"])

    def test_extio_autostart_recovers_stopped_slave(self):
        rc = FakeConnectRC(extio_running=False)
        with patch(
            "jaka_arm.driver.extio_bringup.running", return_value=False
        ), patch(
            "jaka_arm.driver.extio_bringup.ensure_running",
            return_value=(True, ""),
        ) as ensure:
            driver = self._connect(
                rc,
                sdk_password="secret",
                web_user="admin",
                web_password="websecret",
                extio_submodule_id=54052,
                extio_autostart=True,
                extio_start_timeout_s=4.5,
            )
        self.assertTrue(driver._connected)
        ensure.assert_called_once_with(
            rc, "127.0.0.1", 54052, "admin", "websecret", 4.5
        )
        self.assertEqual(rc.calls, ["login", "power_on", "enable_robot"])

    def test_extio_autostart_failure_blocks_enable(self):
        rc = FakeConnectRC(extio_running=False)
        with patch(
            "jaka_arm.driver.extio_bringup.running", return_value=False
        ), patch(
            "jaka_arm.driver.extio_bringup.ensure_running",
            return_value=(False, "slave down"),
        ):
            with self.assertRaises(ConnectionError):
                self._connect(
                    rc, sdk_password="secret", extio_autostart=True
                )
        self.assertEqual(rc.enable_calls, 0)
        self.assertFalse(rc.calls[-1] == "enable_robot")


class TestIkSeedFallback(unittest.TestCase):
    OUT_OF_LIMITS = [0.0, np.radians(200.0), 0.0, 0.0, 0.0, 0.0]

    def _driver_with_solutions(self, solutions, **kwargs):
        class SeedRC(FakeRC):
            def kine_inverse(self, ref_rad, pose):
                self.ik_calls.append((list(ref_rad), list(pose)))
                return (0, list(solutions[min(len(self.ik_calls) - 1,
                                               len(solutions) - 1)]))

        rc = SeedRC(joints=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        d = JakaDriver(ip="127.0.0.1", **kwargs)
        d._rc = rc
        d._connected = True
        return d, rc

    def test_no_seed_only_tries_current_joints(self):
        d, rc = self._driver_with_solutions([self.OUT_OF_LIMITS])
        self.assertFalse(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="free")
        )
        self.assertEqual(len(rc.ik_calls), 1)

    def test_configured_seed_used_as_fallback(self):
        seed = [46.2, -20.6, -76.1, 0.0, -83.4, 76.2]
        valid = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        d, rc = self._driver_with_solutions(
            [self.OUT_OF_LIMITS, valid], ik_seed_deg=seed
        )
        self.assertTrue(
            d.move_pose([0.3, 0.0, 0.2], [0.0, 0.0, 0.0], path="free")
        )
        self.assertEqual(len(rc.ik_calls), 2)
        ref_rad, _ = rc.ik_calls[1]
        for actual, expected in zip(ref_rad, np.radians(seed), strict=True):
            self.assertAlmostEqual(actual, float(expected), places=9)


if __name__ == "__main__":
    unittest.main()
