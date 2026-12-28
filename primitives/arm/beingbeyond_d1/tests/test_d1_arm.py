# SPDX-License-Identifier: MulanPSL-2.0
"""Offline unit tests for the D1 arm primitive.

Mocks beingbeyond_d1_sdk (HeadArmRobot, D1Kinematics) and drives the gRPC
handlers directly with arm_pb2 request messages; no serial port or hardware is
touched.
"""
from __future__ import annotations

import math
import sys
import time
import types
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np


# ── mocked beingbeyond_d1_sdk ────────────────────────────────────────────────
class _FakeRotation:
    def __init__(self, quat):
        self.quat = quat

    @classmethod
    def from_quat(cls, quat):
        return cls(quat)

    def as_matrix(self):
        return np.eye(3)


class _FakeKinematicsConfig:
    def __init__(self, urdf_path=""):
        self.urdf_path = urdf_path
        self.base_link = "link_base"
        self.ee_link = "ee"


class _FakeKinematics:
    """Splits a full 8-vector into head/arm; IK is controlled by tests."""

    next_err = 0.0
    next_q_arm = [0.0] * 6

    def __init__(self, config):
        self.config = config

    def split_q(self, q_full):
        q = np.asarray(q_full, dtype=float)
        return q[:2].copy(), q[2:8].copy()

    def ik_T_ee_with_arm_only(self, T, q_head, q_arm):
        return q_head, np.asarray(self.next_q_arm, dtype=float), self.next_err, 1


class _FakeRobot:
    def __init__(self, urdf_path="", dev="", baudrate=0):
        self.urdf_path = urdf_path
        self.dev = dev
        self.baudrate = baudrate
        self.joint_names = [f"joint_{i}" for i in range(1, 9)]
        self.positions = [0.0] * 8
        self.velocities = [0.0] * 8
        self.set_calls = []
        self.wait_calls = []
        self.closed = False

    def get_positions(self):
        return list(self.positions)

    def get_positions_and_velocities(self):
        return list(self.positions), list(self.velocities)

    def set_positions(self, values):
        self.set_calls.append([float(v) for v in values])
        self.positions = [float(v) for v in values]

    def wait_until_reached(self, target, active_joint_indices=None):
        self.wait_calls.append((list(target), active_joint_indices))

    def close(self):
        self.closed = True


def _install_fake_sdk():
    sdk = types.ModuleType("beingbeyond_d1_sdk")
    head_arm = types.ModuleType("beingbeyond_d1_sdk.head_arm")
    head_arm.HeadArmRobot = _FakeRobot
    pin = types.ModuleType("beingbeyond_d1_sdk.pin_kinematics")
    pin.D1Kinematics = _FakeKinematics
    pin.D1KinematicsConfig = _FakeKinematicsConfig
    urdf = types.ModuleType("beingbeyond_d1_sdk.urdf_path")
    urdf.get_default_urdf_path = lambda: "/fake/model.urdf"
    sdk.head_arm = head_arm
    sdk.pin_kinematics = pin
    sdk.urdf_path = urdf
    sys.modules["beingbeyond_d1_sdk"] = sdk
    sys.modules["beingbeyond_d1_sdk.head_arm"] = head_arm
    sys.modules["beingbeyond_d1_sdk.pin_kinematics"] = pin
    sys.modules["beingbeyond_d1_sdk.urdf_path"] = urdf


_install_fake_sdk()

import arm_pb2  # noqa: E402
import d1_arm.main as main  # noqa: E402


class D1ArmTest(unittest.TestCase):
    def setUp(self):
        self._reset()
        # move_pose() imports scipy lazily, so provide fake modules even when
        # real scipy is not installed or not imported yet.
        transform = types.ModuleType("scipy.spatial.transform")
        transform.Rotation = _FakeRotation
        spatial = types.ModuleType("scipy.spatial")
        spatial.transform = transform
        scipy = types.ModuleType("scipy")
        scipy.spatial = spatial
        self._patch = mock.patch.dict(
            sys.modules,
            {
                "scipy": scipy,
                "scipy.spatial": spatial,
                "scipy.spatial.transform": transform,
            },
        )
        self._patch.start()
        _FakeKinematics.next_err = 0.0
        _FakeKinematics.next_q_arm = [0.0] * 6

    def tearDown(self):
        self._patch.stop()
        self._reset()

    @staticmethod
    def _reset():
        main._robot = None
        main._kin = None
        main._arm_joint_names = []
        main._ik_pos_tol = 0.05
        main._instance_id = ""
        main._base_frame_id = "link_base"
        main._controlled_frame_id = "ee"

    def _init(self):
        res = main.init({})
        self.assertIsInstance(res, main.Ok)
        return main._robot

    def _pose_request(self, **overrides):
        kwargs = dict(
            request_id="req-1",
            deadline_unix_s=time.time() + 30.0,
            position_m=[0.1, 0.2, 0.3],
            quaternion_xyzw=[0.0, 0.0, 0.0, 1.0],
            frame_id="link_base",
            controlled_frame_id="ee",
            path_type="CONTROLLER_PTP",
            speed_scale=1.0,
        )
        kwargs.update(overrides)
        return arm_pb2.MovePose_Request(**kwargs)

    # -- info ────────────────────────────────────────────────────────────────
    def test_info_before_init(self):
        resp = main.info(arm_pb2.GetArmInfo_Request(), None)
        self.assertFalse(resp.ok)
        self.assertTrue(resp.message)

    def test_info_after_init(self):
        self._init()
        resp = main.info(arm_pb2.GetArmInfo_Request(), None)
        self.assertTrue(resp.ok)
        self.assertTrue(resp.instance_id)
        self.assertEqual(resp.base_frame_id, "link_base")
        self.assertEqual(resp.controlled_frame_id, "ee")
        self.assertEqual(list(resp.joint_names), main._arm_joint_names)
        self.assertEqual(len(resp.joint_names), 6)
        self.assertEqual(list(resp.operations), ["move_joint", "move_pose", "set_head"])
        self.assertEqual(list(resp.path_types), ["CONTROLLER_PTP"])
        self.assertEqual(resp.enable_policy, "NOT_APPLICABLE")

    # -- get_state ───────────────────────────────────────────────────────────
    def test_get_state_before_init(self):
        resp = main.get_state(arm_pb2.GetJointState_Response(), None)
        self.assertFalse(resp.ok)
        self.assertTrue(resp.message)

    def test_get_state_slices_arm_joints(self):
        robot = self._init()
        robot.positions = [10.0, 11.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
        robot.velocities = [20.0, 21.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        resp = main.get_state(arm_pb2.GetJointState_Response(), None)
        self.assertTrue(resp.ok)
        self.assertEqual(list(resp.positions), [1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
        self.assertEqual(list(resp.velocities), [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    def test_get_state_hardware_exception(self):
        robot = self._init()
        robot.get_positions_and_velocities = mock.Mock(side_effect=RuntimeError("boom"))
        resp = main.get_state(arm_pb2.GetJointState_Response(), None)
        self.assertFalse(resp.ok)
        self.assertIn("boom", resp.message)

    # -- move_joint ──────────────────────────────────────────────────────────
    def test_move_joint_holds_head(self):
        robot = self._init()
        robot.positions = [0.5, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        resp = main.move_joint(
            arm_pb2.MoveJoint_Request(positions=[1, 2, 3, 4, 5, 6]), None
        )
        self.assertTrue(resp.ok)
        self.assertEqual(len(robot.set_calls), 1)
        sent = robot.set_calls[0]
        self.assertEqual(sent[:2], [0.5, -0.5])
        self.assertEqual(sent[2:], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0])

    def test_move_joint_wrong_length(self):
        self._init()
        resp = main.move_joint(arm_pb2.MoveJoint_Request(positions=[0.0] * 5), None)
        self.assertFalse(resp.ok)

    def test_move_joint_non_finite(self):
        robot = self._init()
        for bad in (float("nan"), float("inf")):
            resp = main.move_joint(
                arm_pb2.MoveJoint_Request(
                    positions=[0.0, 0.0, bad, 0.0, 0.0, 0.0]
                ),
                None,
            )
            self.assertFalse(resp.ok)
        self.assertEqual(robot.set_calls, [])

    def test_move_joint_uninitialized(self):
        resp = main.move_joint(
            arm_pb2.MoveJoint_Request(positions=[0.0] * 6), None
        )
        self.assertFalse(resp.ok)

    # -- move_pose ───────────────────────────────────────────────────────────
    def test_move_pose_valid(self):
        robot = self._init()
        robot.positions = [0.5, -0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        resp = main.move_pose(self._pose_request(), None)
        self.assertTrue(resp.ok)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.run_id)
        self.assertEqual(len(robot.set_calls), 1)
        sent = robot.set_calls[0]
        self.assertEqual(sent[:2], [0.5, -0.5])

    def test_move_pose_non_unit_quat(self):
        self._init()
        resp = main.move_pose(
            self._pose_request(quaternion_xyzw=[1.0, 1.0, 0.0, 0.0]), None
        )
        self.assertFalse(resp.ok)

    def test_move_pose_empty_request_id(self):
        self._init()
        resp = main.move_pose(self._pose_request(request_id=""), None)
        self.assertFalse(resp.ok)

    def test_move_pose_expired_deadline(self):
        self._init()
        resp = main.move_pose(
            self._pose_request(deadline_unix_s=time.time() - 1.0), None
        )
        self.assertFalse(resp.ok)

    def test_move_pose_wrong_frame(self):
        self._init()
        resp = main.move_pose(self._pose_request(frame_id="world"), None)
        self.assertFalse(resp.ok)

    def test_move_pose_wrong_path_type(self):
        self._init()
        resp = main.move_pose(self._pose_request(path_type="JOINT_LINEAR"), None)
        self.assertFalse(resp.ok)

    def test_move_pose_speed_scale_not_one(self):
        self._init()
        resp = main.move_pose(self._pose_request(speed_scale=0.5), None)
        self.assertFalse(resp.ok)

    def test_move_pose_ik_error_above_tol(self):
        robot = self._init()
        _FakeKinematics.next_err = main._ik_pos_tol + 0.01
        resp = main.move_pose(self._pose_request(), None)
        self.assertFalse(resp.ok)
        self.assertEqual(robot.set_calls, [])

    # -- set_head ────────────────────────────────────────────────────────────
    def test_set_head_updates_head_only(self):
        robot = self._init()
        robot.positions = [0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
        resp = main.set_head(arm_pb2.SetHead_Request(yaw=0.25, pitch=-0.5), None)
        self.assertTrue(resp.ok)
        self.assertEqual(len(robot.set_calls), 1)
        sent = robot.set_calls[0]
        self.assertEqual(sent[:2], [0.25, -0.5])
        self.assertEqual(sent[2:], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
        self.assertEqual(len(robot.wait_calls), 1)
        self.assertEqual(robot.wait_calls[0][1], [0, 1])

    def test_set_head_non_finite(self):
        robot = self._init()
        resp = main.set_head(
            arm_pb2.SetHead_Request(yaw=float("nan"), pitch=0.0), None
        )
        self.assertFalse(resp.ok)
        self.assertEqual(robot.set_calls, [])

    # -- shutdown ────────────────────────────────────────────────────────────
    def test_shutdown_closes_and_clears(self):
        robot = self._init()
        res = main.shutdown()
        self.assertIsInstance(res, main.Ok)
        self.assertTrue(robot.closed)
        self.assertIsNone(main._robot)
        self.assertIsNone(main._kin)


if __name__ == "__main__":
    unittest.main()
