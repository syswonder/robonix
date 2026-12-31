"""Joint-aware named motion, with a singular Cartesian goal and valid lift."""

from copy import deepcopy
from unittest.mock import patch, Mock
import unittest
import threading
import time
import numpy as np
from rbnx_arm_manipulation.motion import ArmManipulation


def pose(z=0.1):
    return dict(frame_id="base", position_m=[0.2, 0, z], quaternion_xyzw=[1, 0, 0, 0])


class Workcell:
    def __init__(self, mode="native_pose"):
        self.goal = pose(0.4)
        self.goal_joints = [0.5, 0, 0, 0, 0, 0]
        self.config = {
            "motion_backend": mode,
            "allow_native_pose": True,
            "named_poses": {
                "home": {"joints_rad": self.goal_joints}
            },
        }
        self.frame = "base"
        self.lower = np.array([-1, -1, 0])
        self.upper = np.array([1, 1, 1])
        self.distance = 0.001
        self.angle = 1.0
        self.max_speed = 0.3

    def validate_pose(self, p):
        if p["frame_id"] != "base" or not 0 <= p["position_m"][2] <= 1:
            raise ValueError("workspace")
        return deepcopy(p)

    def named_joints(self, n):
        return self.config["named_poses"][n].get("joints_rad")


class Arm:
    def __init__(self, w):
        self.w = w
        self.actual = dict(
            pose=pose(),
            joints_rad=[0.1, 0, 0, 0, 0, 0],
            enabled=True,
            ready=True,
            stationary=True,
            faults=[],
        )
        self.commands = []
        self.checked = []
        self.operations = {}
        self.done = False
        self.stop_ok = True
        self.reject_lift = False

    def call(self, group, method):
        if method == "state_snapshot":
            return deepcopy(self.actual)
        if method == "arm_capabilities":
            return dict(
                frame_id="base",
                native_joint_move=True,
                native_pose_move=True,
                native_linear_move=True,
                stop=True,
                execute_trajectory=True,
            )
        if method == "stop_motion":
            if self.stop_ok:
                self.actual["stationary"] = True
            return {"stopped": self.stop_ok}
        raise AssertionError(method)

    def exchange(self, group, method, payload):
        if method == "check_pose":
            p = payload["pose"]
            self.checked.append(deepcopy(p))
            if p == self.w.goal:
                raise ValueError("NO_IK: singular named goal")
            if self.reject_lift:
                raise ValueError("NO_IK: clearance")
            return {}
        if method == "native_motion_status":
            return {"state": "SUCCEEDED" if self.done else "RUNNING", "message": ""}
        if method in ("native_move_pose", "native_move_joints", "execute_trajectory"):
            key = str(len(self.commands))
            self.operations[key] = (method, deepcopy(payload))
            self.commands.append((method, deepcopy(payload)))
            self.done = False
            self.actual["stationary"] = False
            return {"run_id": key, "state": "RUNNING"}
        raise AssertionError(method)

    def complete(self):
        method, payload = self.commands[-1]
        if method == "native_move_pose":
            self.actual["pose"] = deepcopy(payload["pose"])
        elif method == "native_move_joints":
            self.actual.update(
                joints_rad=payload["joints_rad"], pose=deepcopy(self.w.goal)
            )
        self.actual["stationary"] = True
        self.done = True


class NamedMotionTests(unittest.TestCase):
    def test_background_progress_does_not_need_status_poll(self):
        m, w, arm = self.make()
        m.stopping.clear()
        m.worker = threading.Thread(target=m._drive_sequences, daemon=True)
        m.worker.start()
        self.addCleanup(m.close)
        run = m.move_to_named(self.request())
        arm.complete()
        until = time.monotonic()+2
        while len(arm.commands) < 2 and time.monotonic() < until:
            time.sleep(.02)
        self.assertEqual(len(arm.commands), 2)
        arm.complete()
        until = time.monotonic()+2
        while m.named_active and time.monotonic() < until:
            time.sleep(.02)
        self.assertEqual(m.status({'operation_id':run['operation_id']})['state'], 'SUCCEEDED')

    def make(self, mode="native_pose"):
        w = Workcell(mode)
        arm = Arm(w)
        with patch("rbnx_arm_manipulation.motion.Workcell", return_value=w):
            m = ArmManipulation({}, arm)
        m.close()
        return m, w, arm

    def request(self, **kwargs):
        return dict(
            pose_name="home",
            speed_scale=0.1,
            clearance={
                "height_m": 0.3,
                "speed_scale": 0.05,
                "require_downward_tool": True,
                "vertical_tolerance_deg": 2,
            },
            **kwargs,
        )

    def test_singular_goal_lift_then_joint_move_and_joint_arrival(self):
        m, w, arm = self.make()
        r = m.move_to_named(self.request())
        key = r["operation_id"]
        self.assertEqual([x[0] for x in arm.commands], ["native_move_pose"])
        self.assertEqual(arm.checked, [pose(0.3)])
        arm.complete()
        m.tick()
        status = m.status({"operation_id": key})
        self.assertEqual(status["phase"], "NAMED_JOINTS")
        self.assertEqual(arm.commands[-1][0], "native_move_joints")
        # Repeated polling cannot dispatch the final command twice.
        m.status({"operation_id": key})
        self.assertEqual(len(arm.commands), 2)
        arm.complete()
        arm.actual["pose"] = pose(0.45)
        m.tick()
        self.assertEqual(m.status({"operation_id": key})["state"], "SUCCEEDED")

    def test_same_tcp_different_joint_configuration_is_not_skipped(self):
        m, w, arm = self.make()
        arm.actual["pose"] = deepcopy(w.goal)
        m.move_to_named(self.request())
        self.assertEqual(arm.commands[0][0], "native_move_joints")

    def test_already_at_joint_goal_does_not_dispatch(self):
        m, w, arm = self.make()
        arm.actual["joints_rad"] = w.goal_joints.copy()
        r = m.move_to_named(self.request())
        self.assertEqual(r["state"], "SUCCEEDED")
        self.assertEqual(arm.commands, [])
        self.assertEqual(
            m.status({"operation_id": r["operation_id"]})["state"], "SUCCEEDED"
        )

    def test_joint_arrival_does_not_accept_only_matching_tcp(self):
        m, w, arm = self.make()
        arm.actual["pose"] = deepcopy(w.goal)
        r = m.move_to_named(self.request())
        arm.done = True
        arm.actual["stationary"] = True
        m.tick()
        self.assertEqual(
            m.status({"operation_id": r["operation_id"]})["state"], "FAILED"
        )

    def test_clearance_failure_blocks_all_motion(self):
        m, w, arm = self.make()
        arm.reject_lift = True
        with self.assertRaisesRegex(ValueError, "clearance"):
            m.move_to_named(self.request())
        self.assertEqual(arm.commands, [])

    def test_disabled_joint_motion_blocks_clearance(self):
        m, w, arm = self.make()
        original = arm.call
        def pose_only(group, method):
            result = original(group, method)
            if method == "arm_capabilities":
                result["native_joint_move"] = False
            return result
        arm.call = pose_only
        with self.assertRaisesRegex(ValueError, "MISSING_CAPABILITY"):
            m.move_to_named(self.request())
        self.assertEqual(arm.commands, [])

    def test_joint_names_are_reordered_for_dispatch_and_arrival(self):
        m, w, arm = self.make()
        names = [f"j{i}" for i in range(6)]
        arm.actual.update(joint_names=names, pose=pose(.4))
        w.config["named_poses"]["home"]["joint_names"] = names[::-1]
        result = m.move_to_named(self.request())
        self.assertEqual(arm.commands[0][0], "native_move_joints")
        self.assertEqual(arm.commands[0][1]["joints_rad"], w.goal_joints[::-1])
        arm.complete()
        m.tick()
        self.assertEqual(m.status(result)["state"], "SUCCEEDED")

    def test_joint_limits_checked_before_clearance(self):
        m, w, arm = self.make()
        original = arm.call
        def limits(group, method):
            result = original(group, method)
            if method == "arm_capabilities":
                result.update(lower_limits_rad=[-.2] * 6, upper_limits_rad=[.2] * 6)
            return result
        arm.call = limits
        with self.assertRaisesRegex(ValueError, "JOINT_LIMIT"):
            m.move_to_named(self.request())
        self.assertFalse(arm.commands)

    def test_invalid_joint_vector_is_rejected_before_lift(self):
        for joints in [None, [], [0] * 5, [float("nan")] * 6]:
            m, w, arm = self.make()
            w.config["named_poses"]["home"]["joints_rad"] = joints
            with self.assertRaises(ValueError):
                m.move_to_named(self.request())
            self.assertEqual(arm.commands, [])

    def test_native_cannot_claim_sampled_collision(self):
        m, w, arm = self.make()
        with self.assertRaisesRegex(ValueError, "collision-checked"):
            m.move_to_named(self.request(minimum_motion_check="sampled_collision"))
        self.assertEqual(arm.commands, [])

    def test_standard_cancel_only_targets_current_child(self):
        m, w, arm = self.make()
        run = m.move_to_named(self.request())
        child_id = m.targets[run["operation_id"]]["child_id"]
        arm.arm_protocol = object()
        arm.exchange = Mock(side_effect=[dict(accepted=True, stopped=True), dict(state="CANCELED")])
        arm.actual["stationary"] = True
        arm.stop_ok = False
        self.assertEqual(m.cancel(run)["state"], "CANCELED")
        self.assertEqual(arm.exchange.call_args_list[0].args,
                         ("arm", "cancel_motion", {"operation_id": child_id}))
        self.assertEqual(m.cancel(run)["state"], "CANCELED")
        self.assertEqual(arm.exchange.call_count, 2)
        self.assertEqual(len(arm.commands), 1)

    def test_cancel_after_lift_completion_never_starts_joint_move(self):
        m, w, arm = self.make()
        r = m.move_to_named(self.request())
        arm.complete()
        self.assertEqual(
            m.cancel({"operation_id": r["operation_id"]})["state"], "CANCELED"
        )
        self.assertEqual(len(arm.commands), 1)
        m.status({"operation_id": r["operation_id"]})
        self.assertEqual(len(arm.commands), 1)

    def test_unconfirmed_stop_keeps_sequence_blocked(self):
        m, w, arm = self.make()
        r = m.move_to_named(self.request())
        arm.complete()
        arm.stop_ok = False
        with self.assertRaisesRegex(ValueError, "STOP_UNCONFIRMED"):
            m.cancel({"operation_id": r["operation_id"]})
        self.assertEqual(
            m.status({"operation_id": r["operation_id"]})["state"], "CANCELING"
        )
        self.assertEqual(len(arm.commands), 1)
        with self.assertRaisesRegex(ValueError, "BUSY"):
            m.move_to_joints({"joints_rad": [0] * 6, "speed_scale": 0.1})

    def test_bad_clearance_arrival_blocks_joint_segment(self):
        m, w, arm = self.make()
        r = m.move_to_named(self.request())
        arm.done = True
        arm.actual["stationary"] = True
        m.tick()
        self.assertEqual(
            m.status({"operation_id": r["operation_id"]})["state"], "FAILED"
        )
        self.assertEqual(len(arm.commands), 1)

    def test_low_tilted_tool_is_not_silently_moved(self):
        m, w, arm = self.make()
        arm.actual["pose"]["quaternion_xyzw"] = [0, 0, 0, 1]
        with self.assertRaisesRegex(ValueError, "tilted"):
            m.move_to_named(self.request())
        self.assertEqual(arm.commands, [])

    def test_model_backend_uses_joint_path_without_final_ik(self):
        m, w, arm = self.make("model_trajectory")
        planner = Mock()
        planner.plan.return_value = [
            np.array(arm.actual["joints_rad"]),
            np.array([0.3, 0, 0, 0, 0, 0]),
        ]
        planner.fk.return_value = deepcopy(w.goal)
        planner.joint_path.return_value = [np.array(w.goal_joints)]
        m._model = Mock(return_value=planner)
        m._execute = Mock(return_value={"operation_id": "model", "state": "RUNNING"})
        m.move_to_named(self.request(minimum_motion_check="sampled_collision"))
        self.assertEqual(planner.plan.call_count, 1)
        self.assertEqual(
            planner.plan.call_args.args[1], [{"pose": pose(0.3), "path": "linear"}]
        )
        planner.ik.assert_not_called()
        planner.joint_path.assert_called_once()
        self.assertEqual(m._execute.call_args.args[3], {"joints_rad": w.goal_joints})

    def test_unknown_joint_dispatch_is_not_replayed_by_status(self):
        m, w, arm = self.make()
        r = m.move_to_named(self.request())
        arm.complete()
        original = arm.exchange
        attempts = []

        def fail_joint(group, method, payload):
            if method == "native_move_joints":
                attempts.append(method)
                raise ConnectionError("ACK lost")
            return original(group, method, payload)

        arm.exchange = fail_joint
        m.tick()
        self.assertEqual(
            m.status({"operation_id": r["operation_id"]})["state"], "OUTCOME_UNKNOWN"
        )
        self.assertEqual(attempts, ["native_move_joints"])
        with self.assertRaisesRegex(ValueError, "BUSY"):
            m.move_to_named(self.request())
        self.assertEqual(
            m.cancel({"operation_id": r["operation_id"]})["state"], "CANCELED"
        )

    def test_reached_model_goal_still_requires_collision_validation(self):
        m, w, arm = self.make("model_trajectory")
        arm.actual["joints_rad"] = w.goal_joints.copy()
        planner = Mock()
        planner.collision.return_value = "tool/table"
        m._model = Mock(return_value=planner)
        with self.assertRaisesRegex(ValueError, "COLLISION_RISK"):
            m.move_to_named(self.request(minimum_motion_check="sampled_collision"))
        self.assertEqual(arm.commands, [])

    def test_real_mujoco_model_lift_then_joint_goal_without_final_ik(self):
        from rbnx_arm_manipulation.robot_model import ModelPlanner

        xml = """<mujoco><compiler angle="radian"/><worldbody><body name="lift">
        <inertial pos="0 0 0" mass=".1" diaginertia=".001 .001 .001"/>
        <joint name="lift" type="slide" axis="0 0 1" range="0 .6"/>
        <body name="yaw"><joint name="yaw" axis="0 0 1" range="-1 1"/>
        <geom type="sphere" size=".02" mass=".1"/>
        <site name="tcp" pos=".2 0 0" quat="0 1 0 0"/>
        </body></body></worldbody></mujoco>"""
        m, w, arm = self.make("model_trajectory")
        import mujoco
        planner = ModelPlanner(
            {"spec": mujoco.MjSpec.from_string(xml), "joint_names": ["lift", "yaw"], "tool_site": "tcp"}, w
        )
        start = np.array([0.1, 0.2])
        goal = np.array([0.15, 0])
        w.goal = planner.fk(goal)
        w.goal_joints = goal.tolist()
        w.config["named_poses"]["home"] = {"joints_rad": w.goal_joints}
        arm.actual.update(pose=planner.fk(start), joints_rad=start.tolist())
        original = planner.ik

        def reject_final_ik(value, seed):
            if value == w.goal:
                raise ValueError("NO_IK: singular goal")
            return original(value, seed)

        planner.ik = Mock(side_effect=reject_final_ik)
        m._model = Mock(return_value=planner)
        m._execute = Mock(return_value={"operation_id": "checked", "state": "RUNNING"})
        m.move_to_named(self.request(minimum_motion_check="sampled_collision"))
        route = m._execute.call_args.args[1]
        np.testing.assert_allclose(route[0], start)
        np.testing.assert_allclose(route[-1], goal)
        self.assertGreater(len(route), 2)
        self.assertTrue(all(not planner.collision(q) for q in route))
        self.assertTrue(
            all(
                planner.edge(np.asarray(a), np.asarray(b))
                for a, b in zip(route, route[1:])
            )
        )
        self.assertTrue(planner.ik.called)  # clearance really used IK

    def test_old_named_request_without_constraints_still_works(self):
        m, w, arm = self.make()
        m.move_to_named({"pose_name": "home", "speed_scale": 0.1})
        self.assertEqual(arm.checked, [])
        self.assertEqual(arm.commands[0][0], "native_move_joints")


class ArrivalSettlementTests(unittest.TestCase):
    def make(self):
        w = Workcell()
        arm = Arm(w)
        with patch("rbnx_arm_manipulation.motion.Workcell", return_value=w):
            m = ArmManipulation({}, arm)
        m.close()
        return m, w, arm

    def measured(self, arm, **overrides):
        state = deepcopy(arm.actual)
        state.update(
            joints_rad=[0.2, 0, 0, 0, 0, 0],
            pose=pose(0.1),
            stationary=True,
            ready=True,
            enabled=True,
            faults=[],
        )
        state.update(overrides)
        return state

    def start_joint_motion(self, m, arm):
        run = m.move_to_joints(
            {"joints_rad": [0.2, 0, 0, 0, 0, 0], "speed_scale": 0.1}
        )
        arm.done = True
        return run

    def wait_past_settle(self, m, key):
        deadline = m.targets[key]["settle_deadline"]
        time.sleep(max(0.0, deadline - time.monotonic()) + 0.005)

    def test_arrival_settles_when_feedback_becomes_stationary(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        m._measured = Mock(
            side_effect=[
                self.measured(arm, stationary=False),
                self.measured(arm, stationary=True),
            ]
        )
        first = m.status({"operation_id": run["operation_id"]})
        self.assertEqual(first["state"], "RUNNING")
        self.assertIn("settle", first["message"].lower())
        self.assertEqual(first["pose"], pose(0.1))
        self.assertFalse(m.pending_reconciliation)
        self.assertEqual(m.active_motion, run["operation_id"])
        second = m.status({"operation_id": run["operation_id"]})
        self.assertEqual(second["state"], "SUCCEEDED")
        self.assertFalse(m.pending_reconciliation)
        self.assertIsNone(m.active_motion)
        self.assertEqual(m._measured.call_count, 2)

    def test_arrival_timeout_reports_stationary_failure(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        m._measured = Mock(
            return_value=self.measured(arm, stationary=False)
        )
        with patch(
            "rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 0.05
        ):
            first = m.status({"operation_id": run["operation_id"]})
            self.assertEqual(first["state"], "RUNNING")
            self.wait_past_settle(m, run["operation_id"])
            status = m.status({"operation_id": run["operation_id"]})
        self.assertEqual(status["state"], "FAILED")
        self.assertIn(
            "Arrival failed the measured pose or idle check", status["message"]
        )
        self.assertIn("stationary=False", status["message"])
        self.assertTrue(m.pending_reconciliation)
        self.assertEqual(m._measured.call_count, 2)
        self.assertNotIn("settle_deadline", m.targets[run["operation_id"]])

    def test_arrival_timeout_reports_pose_error(self):
        m, w, arm = self.make()
        run = m.move_to_pose(
            {"pose": pose(0.3), "path": "free", "speed_scale": 0.1}
        )
        arm.done = True
        drifted = pose(0.3)
        drifted["position_m"] = [0.2023, 0.0, 0.3]
        m._measured = Mock(return_value=self.measured(arm, pose=drifted))
        with patch(
            "rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 0.05
        ):
            first = m.status({"operation_id": run["operation_id"]})
            self.assertEqual(first["state"], "RUNNING")
            self.wait_past_settle(m, run["operation_id"])
            status = m.status({"operation_id": run["operation_id"]})
        self.assertEqual(status["state"], "FAILED")
        self.assertIn(
            "Arrival failed the measured pose or idle check", status["message"]
        )
        self.assertIn("pose_error=2.30mm", status["message"])
        self.assertTrue(m.pending_reconciliation)
        self.assertNotIn("settle_deadline", m.targets[run["operation_id"]])

    def test_arrival_timeout_reports_joint_and_ready_failures(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        m._measured = Mock(
            return_value=self.measured(
                arm, joints_rad=[0.21, 0, 0, 0, 0, 0], ready=False
            )
        )
        with patch(
            "rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 0.05
        ):
            first = m.status({"operation_id": run["operation_id"]})
            self.assertEqual(first["state"], "RUNNING")
            self.wait_past_settle(m, run["operation_id"])
            status = m.status({"operation_id": run["operation_id"]})
        self.assertEqual(status["state"], "FAILED")
        self.assertIn("joint_error=", status["message"])
        self.assertIn("ready=False", status["message"])
        self.assertTrue(m.pending_reconciliation)
        self.assertNotIn("settle_deadline", m.targets[run["operation_id"]])

    def test_arrival_fault_fails_without_settle_wait(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        m._measured = Mock(
            return_value=self.measured(arm, faults=["protective stop"])
        )
        with patch(
            "rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 5.0
        ):
            started = time.monotonic()
            status = m.status({"operation_id": run["operation_id"]})
            elapsed = time.monotonic() - started
        self.assertEqual(status["state"], "FAILED")
        self.assertIn("faults=protective stop", status["message"])
        self.assertEqual(m._measured.call_count, 1)
        self.assertNotIn("settle_deadline", m.targets[run["operation_id"]])
        self.assertLess(elapsed, 1.0)

    def test_stop_during_settle_reaches_primitive_before_window_expires(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        settling = threading.Event()
        timestamps = {}
        original_call = arm.call

        def call(group, method):
            if method == "stop_motion":
                timestamps["stop"] = time.monotonic()
            return original_call(group, method)

        arm.call = call

        def feedback():
            if "settling" not in timestamps:
                timestamps["settling"] = time.monotonic()
                settling.set()
            return self.measured(arm, stationary=arm.actual["stationary"])

        m._measured = Mock(side_effect=feedback)
        states = []
        errors = []
        stop_result = []

        def poll():
            try:
                until = time.monotonic() + 5
                while time.monotonic() < until:
                    state = m.status({"operation_id": run["operation_id"]})["state"]
                    states.append(state)
                    if state not in ("PENDING", "RUNNING"):
                        break
                    time.sleep(0.005)
            except Exception as error:
                errors.append(error)

        def stop():
            try:
                if not settling.wait(5):
                    errors.append(AssertionError("settling never started"))
                    return
                stop_result.append(m.stop())
            except Exception as error:
                errors.append(error)

        with patch("rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 1.0):
            poller = threading.Thread(target=poll)
            stopper = threading.Thread(target=stop)
            poller.start()
            stopper.start()
            poller.join(6)
            stopper.join(6)
        self.assertEqual(errors, [])
        self.assertFalse(poller.is_alive())
        self.assertFalse(stopper.is_alive())
        self.assertTrue(stop_result[0]["stopped"])
        self.assertEqual(states[-1], "CANCELED")
        self.assertLess(timestamps["stop"] - timestamps["settling"], 0.25)

    def test_cancel_during_settle_dispatches_stop_before_window_expires(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        m._measured = Mock(return_value=self.measured(arm, stationary=False))
        stops = []
        original_call = arm.call

        def call(group, method):
            if method == "stop_motion":
                stops.append(time.monotonic())
            return original_call(group, method)

        arm.call = call
        with patch("rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 1.0):
            first = m.status({"operation_id": run["operation_id"]})
            self.assertEqual(first["state"], "RUNNING")
            started = time.monotonic()
            result = m.cancel({"operation_id": run["operation_id"]})
            elapsed = time.monotonic() - started
        self.assertEqual(result["state"], "CANCELED")
        self.assertEqual(len(stops), 1)
        self.assertLess(elapsed, 0.25)

    def test_background_tick_finishes_settling_operation(self):
        m, w, arm = self.make()
        run = self.start_joint_motion(m, arm)
        stationary = threading.Event()
        m._measured = Mock(
            side_effect=lambda: self.measured(arm, stationary=stationary.is_set())
        )
        with patch("rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 1.0):
            first = m.status({"operation_id": run["operation_id"]})
            self.assertEqual(first["state"], "RUNNING")
            m.stopping.clear()
            m.worker = threading.Thread(target=m._drive_sequences, daemon=True)
            m.worker.start()
            self.addCleanup(m.close)
            time.sleep(0.15)
            self.assertEqual(
                m.status({"operation_id": run["operation_id"]})["state"], "RUNNING"
            )
            stationary.set()
            until = time.monotonic() + 2
            while m.active_motion and time.monotonic() < until:
                time.sleep(0.02)
        self.assertEqual(
            m.status({"operation_id": run["operation_id"]})["state"], "SUCCEEDED"
        )
        self.assertIsNone(m.active_motion)
        self.assertFalse(m.pending_reconciliation)

    def test_scoped_cancel_of_succeeded_motion_resolves_without_settle(self):
        m, w, arm = self.make()
        arm.arm_protocol = object()
        run = self.start_joint_motion(m, arm)
        arm.actual["stationary"] = True
        m._measured = Mock(return_value=self.measured(arm, stationary=False))
        arm.exchange = Mock(
            side_effect=[
                dict(accepted=True, stopped=True),
                dict(state="SUCCEEDED"),
                dict(state="SUCCEEDED"),
            ]
        )
        with patch("rbnx_arm_manipulation.motion.ARRIVAL_SETTLE_TIMEOUT_S", 5.0):
            started = time.monotonic()
            result = m.cancel({"operation_id": run["operation_id"]})
            elapsed = time.monotonic() - started
        self.assertEqual(result["state"], "FAILED")
        self.assertTrue(m.pending_reconciliation)
        self.assertLess(elapsed, 1.0)


if __name__ == "__main__":
    unittest.main()
