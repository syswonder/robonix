# SPDX-License-Identifier: MulanPSL-2.0
"""Offline regression checks using the arm's URDF; no serial/CAN access."""

import copy
import logging
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from arm7aix.api.robot import Arm7Aix, MotionHandle
from arm7aix.config import ConfigStore
from arm7aix.errors import MotionError, PathPlanningError, StateError
from arm7aix.kinematics.pose import Pose
from arm7aix.motion.planner import MotionPlanner


ROOT = Path(__file__).resolve().parents[1]
START = np.array([0.0, -0.8, 0.8, -1.5, 0.6, 0.7, 0.2])
GOAL_Q = START + np.array([0.05, 0.03, -0.03, 0.02, 0.01, -0.02, 0.02])


class MovePEndpointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = Arm7Aix.__new__(Arm7Aix)
        cls.model._root = ROOT
        cls.model._config = ConfigStore(ROOT / "config/arm7aix.yaml").get()
        cls.model._configure_model(cls.model._config)

    def setUp(self):
        self.robot = Arm7Aix.__new__(Arm7Aix)
        self.robot._kinematics = self.model._kinematics
        self.robot._motor_maps = self.model._motor_maps
        self.robot._config = copy.deepcopy(self.model._config)
        self.robot._logger = logging.getLogger("test.movep")
        self.planner = MotionPlanner(
            self.robot._kinematics, self.model._ik, self.robot._config,
        )
        self.goal = self.robot._kinematics.forward(GOAL_Q)

    def test_reachable_target_obeys_tcp_and_joint_limits(self):
        # Make acceleration limiting necessary, rather than testing speed alone.
        self.robot._config["motion"]["cartesian_acceleration_m_s2"] = 0.01
        samples, _, duration = self.planner.movep_endpoint(
            START, self.goal, linear_speed_m_s=0.05, speed_scale=0.5,
        )
        times = np.linspace(0.0, duration, 1501)
        positions, velocities, accelerations = map(
            np.stack, zip(*(samples.sample_at(t) for t in times)),
        )
        np.testing.assert_allclose(positions[0], START, atol=1e-9)
        actual = self.robot._kinematics.forward(positions[-1])
        self.assertLessEqual(np.linalg.norm(actual[:3, 3] - self.goal[:3, 3]), 0.002)
        angle = np.arccos(np.clip(
            (np.trace(actual[:3, :3].T @ self.goal[:3, :3]) - 1.0) / 2.0,
            -1.0, 1.0,
        ))
        self.assertLessEqual(angle, 0.015)
        tcp_velocities = self.robot._kinematics.linear_velocity_batch(positions, velocities)
        self.assertLessEqual(np.max(np.linalg.norm(tcp_velocities, axis=1)), 0.025)
        tcp_accelerations = np.diff(tcp_velocities, axis=0) / (times[1] - times[0])
        self.assertLessEqual(np.max(np.linalg.norm(tcp_accelerations, axis=1)), 0.0025)
        for j, motor in enumerate(self.robot._config["motors"].values()):
            limits = motor["limits"]
            self.assertGreaterEqual(np.min(positions[:, j]), limits["q_min"] - 1e-9)
            self.assertLessEqual(np.max(positions[:, j]), limits["q_max"] + 1e-9)
            self.assertLessEqual(np.max(np.abs(velocities[:, j])), limits["velocity"] * 0.5)
            self.assertLessEqual(np.max(np.abs(accelerations[:, j])), limits["acceleration"] * 0.5**2)
            jerk = np.diff(accelerations[:, j]) / (times[1] - times[0])
            self.assertLessEqual(np.max(np.abs(jerk)), limits["jerk"] * 0.5**3)

    def test_requested_speed_is_capped_by_configuration(self):
        self.robot._config["motion"]["cartesian_velocity_m_s"] = 0.02
        samples, _, _ = self.planner.movep_endpoint(START, self.goal, linear_speed_m_s=0.15)
        self.assertLessEqual(samples.planning_diagnostics["peak_linear_speed_m_s"], 0.02)

    def test_unreachable_target_is_rejected(self):
        with self.assertRaisesRegex(PathPlanningError, "IK.*trajectory not dispatched"):
            self.planner.movep_endpoint(START, Pose(10, 10, 10, 0, 0, 0))

    def test_invalid_start_and_speed_are_rejected(self):
        for start in (np.zeros(6), np.full(7, np.nan), np.full(7, 100.0)):
            with self.subTest(start=start), self.assertRaises(PathPlanningError):
                self.planner.movep_endpoint(start, self.goal)
        for speed in (0, -0.1, float("nan"), float("inf"), True):
            with self.subTest(speed=speed), self.assertRaises(PathPlanningError):
                self.planner.movep_endpoint(START, self.goal, linear_speed_m_s=speed)

    def test_nonfinite_ik_result_is_rejected(self):
        with patch.object(self.model._ik, "solve_matrices_batch", return_value=(
            np.full((24, 7), np.nan), np.ones(24, dtype=bool),
        )), self.assertRaises(PathPlanningError):
            self.planner.movep_endpoint(START, self.goal)

    def test_planning_can_be_cancelled(self):
        event = threading.Event()
        event.set()
        self.planner.set_cancel_event(event)
        with self.assertRaisesRegex(PathPlanningError, "cancelled"):
            self.planner.movep_endpoint(START, self.goal)

    def completion_check(self, goal=None):
        _, check = self.robot._tcp_target_completion_check(
            self.goal if goal is None else goal,
            position_tolerance_m=0.01, orientation_tolerance_rad=0.05,
        )
        return check

    def test_completion_requires_fresh_feedback_and_both_tolerances(self):
        self.robot._feedback = Mock(return_value=SimpleNamespace(positions=GOAL_Q))
        self.assertTrue(self.completion_check()()[0])
        self.robot._feedback.assert_called_with(require_fresh=True)
        displaced = self.goal.copy()
        displaced[0, 3] += 0.02
        self.assertFalse(self.completion_check(displaced)()[0])
        pose = Pose.from_matrix(self.goal)
        rotated = Pose(pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw + 0.1)
        self.assertFalse(self.completion_check(rotated)()[0])
        self.robot._feedback.side_effect = StateError("stale feedback")
        reached, diagnostic = self.completion_check()()
        self.assertFalse(reached)
        self.assertIn("stale feedback", diagnostic)

    def test_invalid_completion_tolerances_are_rejected(self):
        for value in (0, -1, float("nan"), float("inf"), True, None):
            for key in ("position_tolerance_m", "orientation_tolerance_rad"):
                kwargs = {"position_tolerance_m": 0.01, "orientation_tolerance_rad": 0.05}
                kwargs[key] = value
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    self.robot._tcp_target_completion_check(self.goal, **kwargs)

    def test_motion_worker_reports_completion_and_cancellation(self):
        for outcome in ("reached", "missed", "cancelled", "settlement_stopped"):
            with self.subTest(outcome=outcome):
                robot = self.robot
                robot._lock = threading.RLock()
                robot._motion_abort = threading.Event()
                robot._phase = "MOVING_POS_VEL"
                robot._stop_kind = None
                robot._fault = None
                robot._enabled = False
                robot._reference_q = GOAL_Q.copy()
                robot._motion_joint_speed_limits = np.ones(7)
                robot._wait_for_settlement = Mock(return_value=outcome != "settlement_stopped")
                robot._park_after_pos_vel_motion = Mock()
                handle = MotionHandle(robot)
                handle.duration_s = 0.0
                handle._trajectory_clock = SimpleNamespace(elapsed=lambda now: 1.0)
                handle._completion_check = Mock(return_value=(outcome == "reached", "TCP error"))
                robot._active_motion = handle
                if outcome == "cancelled":
                    handle._cancel_requested.set()
                    handle._cancel_hold_sent = True
                samples = SimpleNamespace(sample_at=lambda t: (GOAL_Q, np.zeros(7), np.zeros(7)))
                robot._run_motion(handle, samples, 0.005, 0.005)
                self.assertTrue(handle.done)
                self.assertIs(handle.target_pose_reached, outcome == "reached")
                if outcome == "reached":
                    self.assertIs(handle.wait(), handle)
                    self.assertIsNone(handle.target_pose_error)
                else:
                    with self.assertRaises(MotionError):
                        handle.wait()
                if outcome in ("cancelled", "settlement_stopped"):
                    handle._completion_check.assert_not_called()


if __name__ == "__main__":
    unittest.main()
