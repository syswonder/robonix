"""Offline integration through the generated MCP tools; never opens a device."""
import asyncio
import base64
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from uuid import uuid4

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
os.environ["ROBONIX_PICK_CONFIG_ROOT"] = str(ROOT)
sys.path.insert(0, str(ROOT / "scripts"))
from deployment_packages import package_path

manifest = yaml.safe_load((ROOT / "robonix_manifest.yaml").read_text())
packages = {p["name"]: p for group in ("service", "skill") for p in manifest[group]}
for item in packages.values():
    package = package_path(item, ROOT)
    sys.path.extend(str(package / part) for part in ("", "rbnx-build/codegen/robonix_mcp_types",
                                                    "rbnx-build/codegen/proto_gen"))

from rbnx_object_detect_for_arm import provider as detector
from rbnx_grasp_planning import provider as planner
from rbnx_arm_manipulation import provider as motion
from rbnx_pick.tasks import PickTasks

sys.path.insert(0, str(ROOT / "scripts"))
from check_deployment import check


class Bench:
    camera_protocol = "standard"

    def __init__(self):
        self.moves = []
        self.commands = []
        self.holding = False
        self.enabled = False
        self.names = {"detector": detector, "planner": planner, "motion": motion}
        camera = dict(packages["object_detect_for_arm"]["config"], backend="color",
                      clock_skew_tolerance_s=0, color_targets=[
                          dict(aliases=["block"], hsv=[[[40, 120, 120], [80, 255, 255]]])])
        detector.component = detector.ObjectDetectionForArm(camera, self)
        planner.component = planner.GraspPlanning(packages["grasp_planning"]["config"], self)
        motion.component = motion.ArmManipulation(dict(packages["arm_manipulation"]["config"], motion_state_path=""), self)
        cell = motion.component.workcell
        self.measured_home = dict(frame_id=cell.frame, position_m=[-.2, 0., .55], quaternion_xyzw=[1, 0, 0, 0])
        self.pose = self.measured_home
        self.joints = cell.ready_joints
        self.joint_names = cell.ready_joint_names
        self.cal = cell.calibration
        width, height = self.cal["image_size"]
        image = np.zeros((height, width, 3), np.uint8)
        center = np.mean(self.cal["valid_pixel_polygon"], axis=0)
        corners = cv2.boxPoints((tuple(center), (48, 24), 32))
        cv2.fillPoly(image, [corners.astype(np.int32)], (0, 255, 0))
        self.image = base64.b64encode(image.tobytes()).decode()

    def gripper_state(self):
        sec, ns = divmod(time.time_ns(), 10**9)
        return dict(state=dict(grasp_state=2 if self.holding else 1, motion_state=2,
                               stamp=dict(sec=sec, nanosec=ns),
                               opening_width_valid=False, opening_width_m=0.), faults=[])

    def call(self, group, method, **request):
        if group in self.names:
            tool = {"detect": "detect_object", "plan": "grasp_request"}.get(method, method)
            app = self.names[group].provider._mcp_app
            response = asyncio.run(app.call_tool(tool, request))
            result = response[1] if isinstance(response, tuple) else json.loads(response[0].text)
            if not result["ok"]:
                raise ValueError(result["message"])
            return result
        if group == "camera":
            sec, ns = divmod(time.time_ns(), 10**9)
            size = self.cal["image_size"]
            meta = dict(width=size[0], height=size[1], header=dict(
                frame_id="color", stamp=dict(sec=sec, nanosec=ns)))
            rgb = dict(**meta, encoding="bgr8", step=3*size[0], data=self.image)
            return dict(sample_id=uuid4().hex, sensor_id="bench", images=dict(rgb=rgb),
                        camera_info=dict(**meta, k=[610,0,640,0,610,360,0,0,1]),
                        calibration_revision=self.cal["camera_key"], age_s=0.,
                        depth_valid=False, timestamp_uncertainty_s=0.)
        if group == "gripper":
            if method == "info":
                return dict(opening_width_range_valid=False,
                            grip_without_expected_object_width_supported=True)
            if method in ("grip", "open"):
                self.commands.append(method)
                self.holding = method == "grip"
            return dict(holding=self.holding, moving=False, faults=[], sampled_at_unix_s=time.time())
        if method == "arm_capabilities":
            return dict(native_joint_move=True, native_pose_move=True, native_linear_move=True,
                        frame_id="base", stop=True, ensure_enabled=True)
        if method == "ensure_enabled":
            self.enabled = True
        if method in ("state_snapshot", "ensure_enabled"):
            return dict(ready=self.enabled, stationary=True, enabled=self.enabled, pose=self.pose,
                        joints_rad=self.joints, joint_names=self.joint_names, faults=[])
        if method == "stop_motion":
            return {"stopped": True}
        raise AssertionError((group, method))

    def exchange(self, group, method, request):
        if group != "arm":
            return self.call(group, method, **request)
        if method == "check_pose":
            return {"joints_rad": self.joints}
        if method == "native_motion_status":
            return {"state": "SUCCEEDED"}
        if method == "native_move_pose":
            self.pose = request["pose"]
            self.joints = [0.1] * len(self.joints)
        elif method == "native_move_joints":
            self.pose = self.measured_home
            self.joints = request["joints_rad"]
        else:
            raise AssertionError(method)
        self.moves.append(method)
        return dict(run_id=uuid4().hex, state="RUNNING")


class CartesianBench(Bench):
    """XYZ + yaw gantry; integrate trajectory points through MuJoCo FK."""
    xml = """<mujoco><compiler angle="radian"/><worldbody>
        <body name="tool">
            <joint name="x" type="slide" axis="1 0 0" range="-.5 .5"/>
            <joint name="y" type="slide" axis="0 1 0" range="-.5 .5"/>
            <joint name="z" type="slide" axis="0 0 1" range="0 .7"/>
            <joint name="yaw" axis="0 0 1" range="-4 4"/>
            <geom name="tool_shape" type="sphere" size=".008" pos="0 0 .035" mass=".2"/>
            <site name="tcp" quat="0 1 0 0"/>
        </body></worldbody></mujoco>"""

    def __init__(self):
        from rbnx_arm_manipulation.robot_model import ModelPlanner
        super().__init__()
        from rbnx_arm_manipulation.robot_model import load_model
        cell = motion.component.workcell
        self.joint_names = cell.ready_joint_names = ["x", "y", "z", "yaw"]
        self.joints = cell.ready_joints = [-.2, 0., .58, 0.]
        with tempfile.TemporaryDirectory() as directory:
            filename = Path(directory) / "gantry.xml"
            filename.write_text(self.xml)
            cell.config.update(motion_backend="model_trajectory", robot_model=dict(
                format="mjcf", path=str(filename), tool_site="tcp", payload_body="tool",
                collision_model_complete=True))
            self.description = load_model(cell)
            self.model = motion.component._model()
        self.pose = self.model.fk(self.joints)
        policy = planner.component.profiles.profiles["tabletop"]
        policy.update(attached_box_m=[.04, .025, .03], minimum_motion_check="sampled_collision")

    def call(self, group, method, **request):
        if method == "arm_capabilities":
            return dict(execute_trajectory=True, stop=True, ensure_enabled=True, frame_id="base")
        return super().call(group, method, **request)

    def exchange(self, group, method, request):
        if method == "execute_trajectory":
            points = request["trajectory"]["points"]
            assert np.allclose(points[0]["positions"], self.joints)
            for point in points:
                self.joints = point["positions"]
                self.pose = self.model.fk(self.joints)
            self.moves.append(method)
            return dict(run_id=uuid4().hex, state="RUNNING")
        if method == "trajectory_status":
            return {"state": "SUCCEEDED"}
        if method.startswith("native_"):
            raise AssertionError("Gantry does not expose native control")
        return super().exchange(group, method, request)


class StackTest(unittest.TestCase):
    def test_consumers_match_provider_idl(self):
        for primitive, package, messages in (
            ("nova2_arm", "arm_manipulation", ["arm"]),
            ("tg9801_gripper", "pick", ["gripper"]),
        ):
            generated = ROOT / "primitives" / primitive / "rbnx-build/proto-staging"
            client = package_path(packages[package], ROOT) / "client"
            for message in messages:
                filename = message + ".proto"
                self.assertEqual((generated / filename).read_text().rstrip("\n"),
                                 (client / filename).read_text().rstrip("\n"))
        for name in ("Observation", "Detection", "Pose"):
            a = package_path(packages["object_detect_for_arm"], ROOT) / "capabilities/lib/object_observation/msg"
            b = package_path(packages["grasp_planning"], ROOT) / "capabilities/lib/grasp_recipe/msg"
            self.assertEqual((a / (name+".msg")).read_text(), (b / (name+".msg")).read_text())

    def test_plan_not_executable_from_another_start(self):
        bench = Bench()
        self.addCleanup(motion.component.close)
        bench.enabled = True
        target = dict(bench.pose, position_m=[-.25, 0., .4])
        segment = dict(pose=target, stage="PREGRASP", speed_scale=.1, path="free", attached=False)
        plan = motion.component.plan_motion(dict(segments=[segment], tool_revision="tool"))
        bench.pose = dict(target, position_m=[-.3, .1, .3])
        with self.assertRaisesRegex(ValueError, "PLAN_INVALIDATED"):
            motion.component.move_to_pose(dict(plan_id=plan["plan_id"], segment_index=0,
                                               tool_revision="tool", **segment))
        self.assertFalse(bench.moves)


    def hold_profile(self, directory):
        file = Path(directory) / "profiles.yaml"
        profiles = yaml.safe_load((ROOT / packages["pick"]["config"]["profiles_path"]).read_text())
        profiles["profiles"]["tabletop"]["execution"]["auto_place"] = False
        file.write_text(yaml.safe_dump(profiles))
        return str(file)

    def run_configured(self, bench, hold=False, **config):
        self.addCleanup(motion.component.close)
        with tempfile.TemporaryDirectory() as directory:
            if hold:
                config["profiles_path"] = self.hold_profile(directory)
            tasks = PickTasks({**packages["pick"]["config"], **config}, bench)
            if isinstance(bench, CartesianBench):
                tasks.profiles.profiles["tabletop"].update(minimum_motion_check="sampled_collision",
                                                           attached_box_m=[.04, .025, .03])
            op = tasks.submit("pick", "device-matrix", dict(object_description="block", profile_id=""))
            tasks.worker.join(15)
            return tasks.status(op["operation_id"])

    def test_check_device_bindings(self):
        from copy import deepcopy
        deployment = deepcopy(manifest)
        cfg = deployment["skill"][0]["config"]
        self.assertIn(cfg["end_effector_provider_id"], check(deployment, ROOT))
        vision = next(r["config"] for r in deployment["service"]
                      if r["name"] == cfg["object_detect_for_arm_provider_id"])
        vision["camera_protocol"] = "snapshot_grpc"
        self.assertIn("snapshot_grpc", check(deployment, ROOT))
        vision["camera_protocol"] = "snapshot"
        with self.assertRaisesRegex(ValueError, "snapshot .*mcp"):
            check(deployment, ROOT)
        vision["camera_protocol"] = "snapshot_grpc"
        vision["camera_revision"] = "wrong"
        with self.assertRaisesRegex(ValueError, "camera_revision"):
            check(deployment, ROOT)
        vision["camera_protocol"] = "standard"
        cfg["gripper_feedback_transport"] = "ros2"
        with self.assertRaisesRegex(ValueError, "gripper/state .*ros2"):
            check(deployment, ROOT)

    def test_camera_only_configuration_and_calibration_revision(self):
        from rbnx_object_detect_for_arm.scene import Workcell as CameraCell
        from rbnx_pick.scene import Workcell as PickCell
        cell = yaml.safe_load((ROOT / packages["pick"]["config"]["workcell_path"]).read_text())
        with tempfile.TemporaryDirectory() as folder:
            cal = Path(folder) / "cal.json"
            cal.write_bytes((ROOT / cell["calibration_path"]).read_bytes())
            cell["calibration_path"] = str(cal)
            work = Path(folder) / "work.yaml"
            cfg = dict(workcell_path=str(work))
            work.write_text(yaml.safe_dump(dict(frame_id=cell["frame_id"], calibration_path=str(cal))))
            camera = CameraCell(cfg)
            self.assertEqual(camera.calibration_id, camera.calibrated({}).calibration_id)
            work.write_text(yaml.safe_dump(cell))
            before = PickCell(cfg).revision
            cal.write_bytes(cal.read_bytes() + b"\n")
            self.assertNotEqual(before, PickCell(cfg).revision)
            self.assertNotEqual(camera.calibration_id, CameraCell(cfg).calibration_id)

    def test_named_axis_hand_pick_place_home(self):
        class Hand(Bench):
            position = 0.

            def call(self, group, method, **request):
                if group != "hand":
                    return super().call(group, method, **request)
                if method == "move_joint":
                    target = request["targets"][0]["value"]
                    self.commands.append(target)
                    self.position = min(.65, target)
                    return {}
                if method == "info":
                    return dict(joints=[dict(name=n) for n in ("finger", "thumb")])
                assert method == "get_state"
                return dict(state=dict(joints=[dict(name=n, value=self.position) for n in ("finger", "thumb")]),
                            moving=False, faults=[], sampled_at_unix_s=time.time(),
                            contact_forces_valid=False, contacts=[])


        bench = Hand()
        profile = planner.component.profiles.profiles["tabletop"]
        for k in ("jaw_axis_offset_deg", "jaw_alignment_confirmed", "gripper_timeout_s"):
            profile.pop(k, None)
        profile.update(strategy="hand_envelop", geometry="envelop", tool_axis_offset_deg=0.,
                       tool_alignment_confirmed=True, tool_timeout_s=3.,
                       end_effector=dict(kind="hand", preshape="open", release="open", close="wrap",
                           close_sequence=["half", "wrap"],
                           postures={k: dict(finger=v, thumb=v) for k, v in
                                     [("open", 0.), ("half", .3), ("wrap", 1.)]},
                           holding=dict(mode="joint_bands", joint_bands={"finger": [.5, .8], "thumb": [.5, .8]})))
        with tempfile.TemporaryDirectory() as folder:
            profiles = Path(folder) / "profiles.yaml"
            profiles.write_text(yaml.safe_dump(dict(profiles={"tabletop": profile})))
            result = self.run_configured(bench, profiles_path=str(profiles), end_effector_kind="hand",
                                         end_effector_provider_id="hand", hand_feedback_transport="mcp")
        self.assertEqual(result["state"], "SUCCEEDED", result)
        self.assertEqual(bench.commands, [0., .3, 1., 0.])
        self.assertEqual(bench.moves[-1], "native_move_joints")

    def test_trajectory_arm_with_joint_only_feedback(self):
        class JointFeedback(CartesianBench):
            def call(self, group, method, **request):
                state = super().call(group, method, **request)
                if group == "arm" and method == "state_snapshot":
                    state.pop("pose")
                    state["joint_names"] = self.description["joint_names"]
                return state

        bench = JointFeedback()
        self.assertEqual(motion.component.inspect()["pose_source"], "model_fk")
        result = self.run_configured(bench)
        self.assertEqual(result["state"], "SUCCEEDED", result)
        self.assertEqual(set(bench.moves), {"execute_trajectory"})

    def test_named_positions_reject_pose_only_and_obsolete_selector(self):
        from copy import deepcopy
        from rbnx_arm_manipulation.scene import Workcell as MotionCell
        cell = yaml.safe_load((ROOT / packages["pick"]["config"]["workcell_path"]).read_text())
        ready = json.loads((ROOT / cell["ready_pose_path"]).read_text())
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory) / "workcell.yaml"
            deployment = deepcopy(manifest)
            for row in deployment["skill"] + deployment["service"]:
                row["config"]["workcell_path"] = str(work)
            for name in ("ready", "observe", "home"):
                for mode in (None, "pose", "auto", "joints"):
                    target = dict(ready)
                    if mode:
                        target["motion_mode"] = mode
                    else:
                        del target["joints_rad"]
                    cfg = deepcopy(cell)
                    if name == "ready":
                        path = Path(directory) / "ready.json"
                        path.write_text(json.dumps(target))
                        cfg["ready_pose_path"] = str(path)
                    else:
                        cfg["named_poses"][name] = target
                    work.write_text(yaml.safe_dump(cfg))
                    with self.subTest(name=name, mode=mode):
                        with self.assertRaisesRegex(ValueError, "joints_rad|motion_mode"):
                            MotionCell(dict(workcell_path=str(work)))
                        with self.assertRaisesRegex(ValueError, "joints_rad|motion_mode"):
                            check(deployment, ROOT)

    def test_auto_place_off_lifts_then_holds_without_home(self):
        class Carry(Bench):
            def __init__(self):
                super().__init__()
                self.loaded = []

            def exchange(self, group, method, request):
                if group == "arm" and self.holding and method.startswith("native_move"):
                    self.loaded.append((method, request))
                return super().exchange(group, method, request)

        for retreat, heights in ((.2, [.2]), (.04, [.04, .2])):
            with self.subTest(retreat=retreat):
                bench = Carry()
                planner.component.profiles.profiles["tabletop"]["retreat_distance_m"] = retreat
                result = self.run_configured(bench, hold=True)
                self.assertEqual(result["state"], "SUCCEEDED", result)
                self.assertEqual(bench.commands, ["open", "grip"])
                self.assertEqual([m for m, _ in bench.loaded], ["native_move_pose"] * len(heights))
                self.assertEqual(list(result["completed_steps"]), ["pick"])
                self.assertNotIn("native_move_joints", bench.moves)
                for (_, step), height in zip(bench.loaded, heights):
                    self.assertEqual(step["path"], "linear")
                    self.assertAlmostEqual(step["pose"]["position_m"][2],
                                           motion.component.workcell.grasp_z + height)
                self.assertTrue(bench.holding)

    def test_hold_then_independent_place_and_explicit_home(self):
        bench = Bench()
        self.addCleanup(motion.component.close)
        with tempfile.TemporaryDirectory() as directory:
            config = dict(packages["pick"]["config"], profiles_path=self.hold_profile(directory))
            tasks = PickTasks(config, bench)

            def run(kind, **params):
                op = tasks.submit(kind, "separate-" + kind, params)
                tasks.worker.join(15)
                result = tasks.status(op["operation_id"])
                self.assertEqual(result["state"], "SUCCEEDED", result)
                return result

            picked = run("pick", object_description="block", profile_id="")
            self.assertEqual(list(picked["completed_steps"]), ["pick"])
            self.assertTrue(bench.holding)
            before_place = len(bench.moves)
            placed = run("place", destination="白盒子",  # i18n-ok: retained deployment labels and fixtures
                         profile_id="", pose_json="")
            self.assertEqual(list(placed["completed_steps"]), ["place"])
            self.assertFalse(bench.holding)
            self.assertIsNone(tasks.carrying)
            self.assertNotIn("native_move_joints", bench.moves[before_place:])
            run("home", pose_name="home")
            self.assertEqual(bench.moves[-1], "native_move_joints")
            self.assertEqual(bench.commands, ["open", "grip", "open"])

    def test_drop_during_retreat_prevents_home(self):
        class Drop(Bench):
            def exchange(self, group, method, request):
                result = super().exchange(group, method, request)
                if method == "native_move_pose" and self.holding:
                    self.holding = False
                return result

        bench = Drop()
        result = self.run_configured(bench, hold=True)
        self.assertNotEqual(result["state"], "SUCCEEDED")
        self.assertNotIn("native_move_joints", bench.moves)
        self.assertEqual(bench.commands, ["open", "grip"])

    def test_pose_only_arm_rejected_before_enable(self):
        class PoseOnly(Bench):
            def call(self, group, method, **request):
                raw = super().call(group, method, **request)
                if method == "arm_capabilities":
                    raw["native_joint_move"] = False
                return raw

        bench = PoseOnly()
        result = self.run_configured(bench)
        self.assertEqual(result["error"]["code"], "MISSING_CAPABILITY", result)
        self.assertFalse(bench.enabled)
        self.assertFalse(bench.moves or bench.commands)

    def test_rgb_snapshot_joint_observation_and_home(self):
        class SnapshotBench(Bench):
            camera_protocol = "snapshot"
            optical_frame_id = "color"

            def gripper_state(self):
                sec, ns = divmod(time.time_ns(), 10**9)
                return dict(state=dict(grasp_state=2 if self.holding else 1, motion_state=2,
                                       stamp=dict(sec=sec, nanosec=ns),
                                       opening_width_valid=False, opening_width_m=0.))

            def call(self, group, method, **request):
                if group == "camera":
                    self.assert_snapshot = method
                    return dict(image=super().call(group, method)["images"]["rgb"])
                return super().call(group, method, **request)

        bench = SnapshotBench()
        # Even a matching TCP must not skip a different joint configuration.
        bench.joints = [0.1] * len(bench.joints)
        bench.camera_revision = bench.cal["camera_key"]
        result = self.run_configured(bench, gripper_feedback_transport="grpc")
        self.assertEqual(result["state"], "SUCCEEDED", result)
        self.assertEqual(bench.assert_snapshot, "snapshot")
        self.assertEqual(bench.moves[0], "native_move_joints")
        self.assertEqual(bench.moves[-1], "native_move_joints")
        self.assertIn("native_move_pose", bench.moves[1:-1])
        self.assertEqual(bench.commands, ["open", "grip", "open"])

    def test_missing_linear_support_fails_before_enable(self):
        class NoLinear(Bench):
            def call(self, group, method, **request):
                raw = super().call(group, method, **request)
                if method == "arm_capabilities":
                    raw["native_linear_move"] = False
                return raw

        bench = NoLinear()
        result = self.run_configured(bench)
        self.assertEqual(result["error"]["code"], "MISSING_CAPABILITY", result)
        self.assertFalse(bench.enabled)
        self.assertFalse(bench.moves or bench.commands)

    def test_gantry_grasp_and_release(self):
        bench = CartesianBench()
        self.addCleanup(motion.component.close)
        config = dict(packages["pick"]["config"], gripper_feedback_transport="grpc")
        tasks = PickTasks(config, bench)
        tasks.profiles.profiles["tabletop"].update(minimum_motion_check="sampled_collision",
                                                   attached_box_m=[.04, .025, .03])
        op = tasks.submit("pick", "gantry", dict(object_description="block", profile_id=""))
        tasks.worker.join(15)
        result = tasks.status(op["operation_id"])
        self.assertEqual(result["state"], "SUCCEEDED", result)
        self.assertEqual(result["check_level"], "sampled_collision")
        self.assertEqual(bench.commands, ["open", "grip", "open"])
        self.assertEqual(set(bench.moves), {"execute_trajectory"})
        self.assertTrue(np.allclose(bench.joints, [-.2, 0., .58, 0.]))

    def test_attached_box_blocks_otherwise_clear_pose(self):
        from rbnx_arm_manipulation.robot_model import ModelPlanner
        bench = CartesianBench()
        self.addCleanup(motion.component.close)
        cell = motion.component.workcell
        import mujoco
        scene = dict(bench.description, spec=mujoco.MjSpec.from_string(bench.xml.replace("<worldbody>", """<worldbody>
            <geom name="obstacle" type="box" size=".01 .01 .01" pos="-.2 0 .57"/>""")))
        self.assertFalse(ModelPlanner(scene, cell).collision(bench.joints))
        loaded = ModelPlanner(dict(scene, attached_box_m=[.04, .025, .03]), cell)
        self.assertIn("attached_payload", loaded.collision(bench.joints))


    def test_standalone_place_after_skill_restart_uses_live_load(self):
        bench = Bench()
        self.addCleanup(motion.component.close)
        with tempfile.TemporaryDirectory() as directory:
            config = dict(packages["pick"]["config"], profiles_path=self.hold_profile(directory))
            tasks = PickTasks(config, bench)
            pick = tasks.submit("pick", "same", dict(object_description="block", profile_id=""))
            tasks.worker.join(15)
            result = tasks.status(pick["operation_id"])
            self.assertEqual(result["state"], "SUCCEEDED", result)
            self.assertTrue(bench.holding)
            tasks.shutdown()

            tasks = PickTasks(config, bench)
            self.assertEqual(tasks.status(""), {"state": "IDLE"})
            self.assertIsNone(tasks.carrying)
            place = tasks.submit("place", "same", dict(destination="白盒子", profile_id="", pose_json=""))  # i18n-ok: retained deployment labels and fixtures
            tasks.worker.join(15)
            result = tasks.status(place["operation_id"])
            self.assertEqual(result["state"], "SUCCEEDED", result)
            self.assertFalse(bench.holding)
            self.assertEqual(bench.commands, ["open", "grip", "open"])

    def test_repeat_id_runs_two_complete_cycles(self):
        bench = Bench()
        self.addCleanup(motion.component.close)
        tasks = PickTasks(packages["pick"]["config"], bench)
        params = dict(object_description="block", profile_id="")
        ids = []
        for _ in range(2):
            operation = tasks.submit("pick", "same", params)
            ids.append(operation["operation_id"])
            tasks.worker.join(15)
            result = tasks.status(ids[-1])
            self.assertEqual(result["state"], "SUCCEEDED", result)
            self.assertEqual(list(result["completed_steps"]), ["pick", "place", "home"])
            self.assertEqual(bench.moves[-1], "native_move_joints")
            self.assertIsNone(tasks.carrying)
        self.assertNotEqual(*ids)
        self.assertEqual(tasks.status(ids[0])["error"]["code"], "UNKNOWN_OPERATION")
        self.assertEqual(bench.commands, ["open", "grip", "open"] * 2)


if __name__ == "__main__":
    unittest.main()
