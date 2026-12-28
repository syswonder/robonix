# SPDX-License-Identifier: MulanPSL-2.0
import math
import unittest

from aubo_arm.backend import RpcError
from aubo_arm.kinematics import interpolate_pose, matrix_pose, quaternion, rotation_angle, rpy
from aubo_arm.models import (
    C3_JOINT_LIMITS_RAD,
    C3_KINEMATICS,
    I10H_KINEMATICS,
    I5H_KINEMATICS,
    IS7_KINEMATICS,
    ZERO_TCP_OFFSET,
)
from aubo_arm.sim import SimController, solve_ik, tcp_matrix

from helpers import (
    C3_JOINTS,
    C3_TCP,
    I10H_JOINTS,
    I10H_TCP,
    I5H_JOINTS,
    I5H_TCP,
    IS7_JOINTS,
    IS7_TCP,
    Clock,
    c3_settings,
    i10h_settings,
    is7_settings,
    settings,
)

I5H_OFFSET = (0.0, 0.0, 0.16, 0.0, 0.0, 0.0)


class KinematicsTest(unittest.TestCase):
    def test_rpy_quaternion_round_trip(self):
        for angles in ((3.1245, -0.0017, -1.8789), (-3.1412, -0.0005, 1.2895), (0.3, -0.4, 2.5), (0, 0, 0)):
            back = rpy(quaternion(angles))
            self.assertLess(rotation_angle(quaternion(back), quaternion(angles)), 1e-9)

    def test_interpolation_hits_both_ends_and_the_midpoint(self):
        a, b = (0, 0, 0, 3.1, 0, -1.8), (0.1, -0.2, 0.3, 3.1, 0, -1.0)
        self.assertEqual(interpolate_pose(a, b, 0)[:3], (0, 0, 0))
        self.assertLess(math.dist(interpolate_pose(a, b, 1)[:3], b[:3]), 1e-12)
        mid = interpolate_pose(a, b, 0.5)
        self.assertLess(math.dist(mid[:3], (0.05, -0.1, 0.15)), 1e-12)


class SimModelTest(unittest.TestCase):
    def test_c3_zero_pose_and_cell_tcp(self):
        zero = matrix_pose(tcp_matrix(C3_KINEMATICS, ZERO_TCP_OFFSET, [0.0] * 6))
        self.assertLess(math.dist(zero[:3], (0.0, -0.213, 0.782)), 1e-9)
        tcp = matrix_pose(tcp_matrix(C3_KINEMATICS, ZERO_TCP_OFFSET, C3_JOINTS))
        self.assertLess(math.dist(tcp[:3], C3_TCP[:3]), 1e-5)
        self.assertLess(rotation_angle(quaternion(tcp[3:]), quaternion(C3_TCP[3:])), 1e-5)

    def test_i5h_model_reproduces_the_measured_cell_tcp(self):
        tcp = matrix_pose(tcp_matrix(I5H_KINEMATICS, I5H_OFFSET, I5H_JOINTS))
        self.assertLess(math.dist(tcp[:3], I5H_TCP[:3]), 0.0015)
        self.assertLess(rotation_angle(quaternion(tcp[3:]), quaternion(I5H_TCP[3:])), 0.005)

    def test_i10h_model_reproduces_the_measured_cell_tcp(self):
        tcp = matrix_pose(tcp_matrix(I10H_KINEMATICS, ZERO_TCP_OFFSET, I10H_JOINTS))
        self.assertLess(math.dist(tcp[:3], I10H_TCP[:3]), 0.0015)
        self.assertLess(rotation_angle(quaternion(tcp[3:]), quaternion(I10H_TCP[3:])), 0.005)

    def test_is7_model_reproduces_the_measured_cell_tcp(self):
        tcp = matrix_pose(tcp_matrix(IS7_KINEMATICS, ZERO_TCP_OFFSET, IS7_JOINTS))
        self.assertLess(math.dist(tcp[:3], IS7_TCP[:3]), 0.001)
        self.assertLess(rotation_angle(quaternion(tcp[3:]), quaternion(IS7_TCP[3:])), 0.001)

    def test_ik_recovers_joints_for_all_models(self):
        cases = (
            (C3_KINEMATICS, ZERO_TCP_OFFSET, C3_JOINTS, C3_JOINT_LIMITS_RAD),
            (I5H_KINEMATICS, I5H_OFFSET, I5H_JOINTS, None),
            (I10H_KINEMATICS, ZERO_TCP_OFFSET, I10H_JOINTS, None),
            (IS7_KINEMATICS, ZERO_TCP_OFFSET, IS7_JOINTS, None),
        )
        for kin, offset, seed, limits in cases:
            target = matrix_pose(tcp_matrix(kin, offset, [q + 0.05 for q in seed]))
            kwargs = {"joint_limits": limits} if limits is not None else {}
            q = solve_ik(kin, offset, seed, target, **kwargs)
            self.assertIsNotNone(q)
            back = matrix_pose(tcp_matrix(kin, offset, q))
            self.assertLess(math.dist(back[:3], target[:3]), 1e-5)

    def test_ik_fails_for_an_unreachable_pose(self):
        self.assertIsNone(solve_ik(I5H_KINEMATICS, I5H_OFFSET, I5H_JOINTS,
                                   (3.0, 0.0, 0.0, 3.14, 0.0, 0.0)))
        self.assertIsNone(solve_ik(C3_KINEMATICS, ZERO_TCP_OFFSET, C3_JOINTS,
                                   (1.2, 0.0, 0.0, 3.14, 0.0, 0.0),
                                   joint_limits=C3_JOINT_LIMITS_RAD))

    def test_per_joint_c3_limits_are_exposed_and_enforced(self):
        sim = SimController(c3_settings(), clock=Clock())
        self.assertEqual(sim.call("RobotConfig.getJointMaxPositions"), list(C3_JOINT_LIMITS_RAD))
        beyond_elbow = list(C3_JOINTS)
        beyond_elbow[2] = math.radians(160.0)   # exceeds +/-156 deg elbow limit
        with self.assertRaises(RpcError):
            sim.command("MotionControl.moveJoint", [beyond_elbow, 0.5, 0.3, 0.0, 0.0])

    def test_model_profiles_set_expected_defaults_and_reject_unknown_models(self):
        c3 = c3_settings(expected_model="aubo_C3_30")
        self.assertEqual(c3.max_tcp_step_m, 0.4)
        self.assertEqual(c3.required_runtime, "")
        self.assertEqual(c3.sim.tcp_offset, ZERO_TCP_OFFSET)

        i5h = settings(expected_model="aubo_i5H")
        self.assertEqual(i5h.max_tcp_step_m, 0.6)
        self.assertEqual(i5h.required_runtime, "Running")
        self.assertEqual(i5h.sim.tcp_offset, I5H_OFFSET)

        i10h = i10h_settings(expected_model="aubo_i10H_B0")
        self.assertEqual(i10h.max_tcp_step_m, 0.6)
        self.assertEqual(i10h.required_runtime, "")
        self.assertEqual(i10h.sim.tcp_offset, ZERO_TCP_OFFSET)

        is7 = is7_settings(expected_model="aubo_iS7_B1")
        self.assertEqual(is7.max_tcp_step_m, 0.6)
        self.assertEqual(is7.required_runtime, "")
        self.assertEqual(is7.sim.tcp_offset, ZERO_TCP_OFFSET)

        with self.assertRaisesRegex(ValueError, "supported AUBO variant"):
            settings(expected_model="aubo_unknown")


class SimControllerTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.sim = SimController(settings(), clock=self.clock)

    def tcp(self):
        return self.sim.call("RobotState.getTcpPose")

    def test_move_line_follows_a_straight_line_and_finishes(self):
        for cfg in (c3_settings(), settings(), i10h_settings(), is7_settings()):
            clock = Clock()
            sim = SimController(cfg, clock=clock)
            start = sim.call("RobotState.getTcpPose")
            target = list(start)
            target[2] += 0.03
            sim.command("MotionControl.moveLine", [target, 0.2, 0.05, 0.0, 0.0])
            self.assertNotEqual(sim.call("MotionControl.getExecId"), -1)
            clock.advance(0.4)
            mid = sim.call("RobotState.getTcpPose")
            self.assertLess(math.dist(mid[:2], start[:2]), 1e-4)
            self.assertTrue(start[2] < mid[2] < target[2])
            clock.advance(10)
            self.assertEqual(sim.call("MotionControl.getExecId"), -1)
            self.assertLess(math.dist(sim.call("RobotState.getTcpPose")[:3], target[:3]), 1e-5)
            self.assertEqual(max(abs(v) for v in sim.call("RobotState.getJointSpeeds")), 0.0)

    def test_move_line_refuses_an_unreachable_target(self):
        with self.assertRaises(RpcError):
            self.sim.command("MotionControl.moveLine", [[2.0, 0, 0.1, 3.14, 0, 0], 0.2, 0.05, 0, 0])

    def test_stop_freezes_the_arm(self):
        target = list(self.tcp())
        target[2] += 0.05
        self.sim.command("MotionControl.moveLine", [target, 0.2, 0.05, 0.0, 0.0])
        self.clock.advance(0.5)
        self.sim.command("MotionControl.stopLine", [1.0, 2.0])
        frozen = self.tcp()
        self.clock.advance(5)
        self.assertEqual(self.tcp(), frozen)
        self.assertEqual(self.sim.call("MotionControl.getExecId"), -1)

    def test_digital_output_starts_open_and_follows_writes(self):
        self.assertTrue(self.sim.call("IoControl.getStandardDigitalOutput", [5]))
        self.sim.command("IoControl.setStandardDigitalOutput", [5, False])
        self.assertFalse(self.sim.call("IoControl.getStandardDigitalOutput", [5]))

    def test_writes_are_refused_without_motion(self):
        sim = SimController(settings(motion_enabled=False), clock=self.clock)
        with self.assertRaises(RpcError):
            sim.call("IoControl.setStandardDigitalOutput", [5, False])


if __name__ == "__main__":
    unittest.main()
