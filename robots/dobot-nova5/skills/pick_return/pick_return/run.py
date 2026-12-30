# SPDX-License-Identifier: MulanPSL-2.0
"""Execute one independently requested Nova5 pick, place or home action."""
import argparse
from functools import partial
import json
import math
from pathlib import Path
import queue
import signal
import tempfile
import threading
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from handeye.geometry import intersect_pixel_plane, pose_to_transform, target_flange, transform_to_pose
from handeye.grasp import MIN_CLEARANCE_MM, GraspHeights, require_grasp_motion, require_stage
from handeye.test_motion import table_z
from handeye.workflow import ARRIVAL_LIMITS, digest, tcp_transform, within_arrival_tolerance
from pgi_hand.motion import PGISettings
from robonix_device_guard import check_arm_installation
from pick_return import model_api, runtime, session
from pick_return.client import HardwareClient
from pick_return.workspace import check_target, pick_area


HERE = Path(__file__).resolve().parent


class _VisualRejection(RuntimeError):
    """The model explicitly declined the observed path."""


def nearest_yaw(axis_deg, tcp_pose):
    """Compare the two equivalent jaw orientations with the measured, possibly tilted TCP."""
    yaw = (axis_deg + 90) % 180 - 90
    candidates = [yaw, yaw + 180]
    current = Rotation.from_euler("xyz", tcp_pose[3:], degrees=True)
    targets = Rotation.from_euler("xyz", [[180, 0, angle] for angle in candidates], degrees=True)
    return candidates[np.argmin((current.inv() * targets).magnitude())]


def alignment_targets(start_tcp, target_rotation):
    start, target = start_tcp[:3, :3], target_rotation
    total = Rotation.from_matrix(start.T @ target).magnitude()
    # Limit flange travel while rotating around the fixed TCP.
    segments = max(1, math.ceil(math.degrees(total) / 30))
    interpolation = Slerp([0, 1], Rotation.from_matrix([start, target]))
    targets = np.repeat(start_tcp[None, :, :], segments, axis=0)
    targets[:, :3, :3] = interpolation(
        [step / segments for step in range(1, segments + 1)]).as_matrix()
    return targets


def has_clearance(plane, tcp):
    return tcp[2, 3] - table_z(plane, *tcp[:2, 3]) >= MIN_CLEARANCE_MM


def check_setup(config, settings, action):
    """Validate shared motion settings and only the geometry needed by this action."""
    check_arm_installation(config, motion_enabled=True)
    if config["tcp"].get("measured_and_verified") is not True:
        raise ValueError("Verify the measured TCP before motion")
    tcp = tcp_transform(config)
    home = None
    limits = None
    heights = GraspHeights()
    if action != "home":
        PGISettings.from_config(config)
        try:
            heights = GraspHeights(**settings.get("grasp", {}))
        except TypeError as error:
            raise ValueError("Invalid grasp settings") from error
        limits = pick_area(config, settings)
    if action != "place":
        # Pick checks that the planned return is reachable before it closes on the box.
        home = home_target(config, settings, tcp)
    return tcp, home, limits, heights


def home_target(config, settings, tcp):
    home = np.asarray(settings["home_flange_mm_deg"])
    if home.shape != (6,) or home.dtype.kind not in "iuf" or not np.all(np.isfinite(home)):
        raise ValueError("Invalid recorded home flange pose")
    flange = pose_to_transform(home)
    require_grasp_motion(config, home=flange)
    home_tcp = flange @ tcp
    if not has_clearance(config["_plane"], home_tcp):
        raise ValueError(f"Home TCP needs at least {MIN_CLEARANCE_MM} mm table clearance")
    return transform_to_pose(home_tcp)


class Cycle:
    """One action, with all geometry tied to a single calibrated setup."""

    def __init__(self, settings_file, cancel, hardware, action):
        self.cancel = cancel
        self.hardware = hardware
        self.settings = settings = hardware.settings
        config, self.intrinsics, self.handeye, signature = hardware.calibration
        self.config = config
        self.plane = config["_plane"]
        self.tcp, self.home_pose, self.limits, self.heights = check_setup(config, settings, action)
        self.fingerprint = session.fingerprint(settings, signature)
        if action != "home":
            self.max_age = float(config["motion"].get("max_snapshot_age_s", 60))
            if not math.isfinite(self.max_age) or self.max_age <= 0:
                raise ValueError("Invalid snapshot age limit")
        if action == "pick":
            self.height = float(settings["object_height_mm"])
            if not 40 <= self.height <= 60:
                raise ValueError("Measured target height must be 40..60 mm for this grasp")
            if not self.heights.grasp_height_mm < self.height < self.heights.pregrasp_height_mm:
                raise ValueError("The box top must lie between grasp and pregrasp heights")
        artifacts = session.state_path(settings_file, settings).parent / "nova5_rgb"
        session.private_directory(artifacts)
        self.run = Path(tempfile.mkdtemp(prefix="pipeline-", dir=artifacts))
        self.trace = []

    def record(self, stage, data):
        self.trace.append({"stage": stage, "data": data})
        (self.run / "trace.json").write_text(json.dumps(self.trace, indent=2, allow_nan=False) + "\n")
        print(stage, json.dumps(data, ensure_ascii=False), flush=True)

    def hand_status(self):
        runtime.check_cancel(self.cancel)
        return self.hardware.hand_status()

    def hand_move(self, target, *, releasing=False):
        result = runtime.hand_move(self.hardware, target, self.cancel, releasing=releasing)
        self.record("hand", {"target_raw": target, "actual": result})
        return result

    def observe(self):
        self.hardware.view_deadline = time.monotonic() + self.max_age
        image, pose, sample = runtime.observe(
            self.hardware, self.run / f"observe-{len(self.trace):02d}.png",
            self.tcp, self.intrinsics["image_size"], self.cancel)
        self.record("observe", {"image": str(image), "tcp_mm_deg": pose,
                                "capture_stability": sample["capture_stability"]})
        if not sample["status"]["enabled"] or sample["status"]["mode"] != 5:
            raise RuntimeError("Nova5 must be enabled and idle for observation")
        return image, pose

    def check_view(self):
        runtime.check_cancel(self.cancel)
        self.hardware.check_view()

    def decide(self, stage, images, schema, prompt):
        self.check_view()
        request_prompt = (
            "You are making a visual decision for one real robot grasp. Use only the attached "
            f"RGB images and the facts in this prompt. Target: {self.settings['object_description']}. "
            "Return JSON matching the supplied schema. "
            "If the object is missing, a finger may collide, or evidence is insufficient, "
            "choose abort.\n\n" + prompt)
        result = queue.Queue(maxsize=1)

        def request():
            try:
                result.put((model_api.decide(images, HERE / schema, request_prompt,
                                        self.run / f"{stage}.json"), None))
            except Exception as error:
                result.put((None, error))

        # An HTTP timeout must not prevent cancellation of this hardware workflow.
        threading.Thread(target=request, daemon=True).start()
        while True:
            self.check_view()
            try:
                decision, error = result.get(timeout=.05)
                break
            except queue.Empty:
                pass
        if error is not None:
            raise error
        self.check_view()
        if not isinstance(decision.get("reason"), str) or not decision["reason"].strip():
            raise ValueError("Visual decision lacks a reason")
        self.record(stage, decision)
        if decision["decision"] == "abort":
            raise _VisualRejection(f"Model API stopped at {stage}: {decision['reason']}")
        if decision["decision"] != "proceed":
            raise ValueError("Invalid visual decision")
        return decision

    def locate(self, image, pose, stage):
        width, image_height = self.intrinsics["image_size"]
        decision = self.decide(stage, [image], "vision.schema.json",
            f"Image size is {width}x{image_height}. The measured target height is {self.height:g} mm. "
            "Identify the four visible corners of its top face, in any order. Ignore tabletop markings and "
            "the gripper. Proceed only if a single target top face is clear.")
        pixels = np.asarray(decision["top_corners_px"])
        if pixels.shape != (4, 2) or not np.issubdtype(pixels.dtype, np.integer):
            raise ValueError("Model did not return four integer pixel pairs")
        if np.any(pixels < 0) or np.any(pixels[:, 0] >= width) or np.any(pixels[:, 1] >= image_height):
            raise ValueError("Model top corners outside the calibrated image")
        pixels = pixels.astype(float)
        center = pixels.mean(axis=0)
        angles = np.arctan2(pixels[:, 1] - center[1], pixels[:, 0] - center[0])
        pixels = pixels[np.argsort(angles)]
        polygon = pixels.astype(np.float32)
        if not cv2.isContourConvex(polygon) or abs(cv2.contourArea(polygon)) < 150:
            raise ValueError("Target polygon is too small for a grasp")
        camera = target_flange(pose_to_transform(pose), self.tcp) @ np.asarray(self.handeye["T_flange_camera"])
        points = np.asarray([intersect_pixel_plane(pixel, self.intrinsics["K"], self.intrinsics["dist"],
                            camera, self.plane["normal"], self.plane["offset_mm"] - self.height)
                            for pixel in pixels])
        xy = points[:, :2].mean(axis=0)
        check_target(self.config, self.limits, xy, points[:, :2])
        edges = np.roll(points[:, :2], -1, axis=0) - points[:, :2]
        widths = np.linalg.norm(edges, axis=1)
        if widths.min() < 20 or widths.max() > 90:
            raise ValueError("Detected top dimensions outside the box envelope")
        # An unevenly drawn corner can make one long edge appear shortest.
        # Opposite edges together distinguish the two box axes more reliably.
        opposite_pairs = [(0, 2), (1, 3)]
        first, second = min(opposite_pairs,
                            key=lambda pair: float(np.mean(widths[list(pair)])))
        width_m = (widths[first] + widths[second]) / 2000
        if not self.hardware.pgi.min_opening_width_m < width_m < self.hardware.pgi.max_opening_width_m:
            raise ValueError("Estimated box width does not fit the calibrated PGI opening")
        edge = (edges[first] - edges[second]) / 2
        yaw = nearest_yaw(math.degrees(math.atan2(edge[0], -edge[1])), pose)
        self.record("target", {"xy_mm": xy.tolist(), "yaw_deg": yaw,
                          "top_edges_mm": widths.tolist(), "source": stage})
        return xy, yaw, float(widths.max() / widths.min())

    def tcp_target(self, start, xy, clearance):
        check_target(self.config, self.limits, xy)
        target = pose_to_transform(start)
        target[:3, 3] = [float(xy[0]), float(xy[1]), table_z(self.plane, *xy) + clearance]
        return transform_to_pose(target)

    def move(self, purpose, start, target):
        self.check_view()
        actual = runtime.move(self.hardware, self.config, self.plane, purpose, start, target, self.cancel,
                              self.heights)
        self.record("move", {"purpose": purpose, "target_tcp_mm_deg": target,
                             "actual_tcp_mm_deg": actual, "speed_mm_s": self.config["motion"]["speed_mm_s"]})
        return actual

    def align(self, start, purpose, *, yaw=None, orientation=None):
        start_tcp = pose_to_transform(start)
        if orientation is None:
            orientation = Rotation.from_euler("xyz", [180, 0, yaw], degrees=True).as_matrix()
        targets = alignment_targets(start_tcp, orientation)
        pose = start
        for step, target in enumerate(targets):
            stage = purpose if step == len(targets) - 1 else "Wrist transition"
            pose = self.move(stage, pose, transform_to_pose(target))
        return pose

    def checked_state(self):
        sample = runtime.stopped(self.hardware)
        if not (sample["state"]["enabled"] and sample["state"]["mode"] == 5):
            raise RuntimeError("Nova5 must be enabled and in idle TCP mode")
        flange = pose_to_transform(sample["flange_pose_mm_deg"])
        require_grasp_motion(self.config, current=flange)
        measured = flange @ self.tcp
        runtime.check_cancel(self.cancel)
        # A source worker can still import the previous installed runtime until the next build.
        status = sample["hand"] if "hand" in sample else self.hand_status()
        return transform_to_pose(measured), status

    def check_held_box(self, state):
        if state.get("fingerprint") != self.fingerprint:
            raise RuntimeError("Configuration or calibration changed since pick")
        measured, status = self.checked_state()
        robot = self.config["robot"]
        limits = [robot.get(key, maximum) for key, maximum in ARRIVAL_LIMITS.items()]
        if not within_arrival_tolerance(pose_to_transform(measured), pose_to_transform(state["pose"]), *limits):
            raise RuntimeError("Arm moved from the expected pose. Inspect before continuing")
        previous = state["hand"]
        if (status["initialization_raw"] != 1 or status["io_mode_raw"] != 0
                or status["grip_status_raw"] != 2
                or abs(status["position_raw"] - previous["position_raw"]) > 5
                or status["configuration"] != previous["configuration"]):
            raise RuntimeError("Gripper state changed between task actions")
        return measured

    def check_return(self, pose, xy):
        # The same TCP can put the flange outside its box when the wrist turns back.
        hover = pose_to_transform(self.tcp_target(pose, xy, self.heights.retreat_height_mm))
        bottom = pose_to_transform(self.tcp_target(pose, xy, self.heights.grasp_height_mm))
        require_grasp_motion(self.config, grasp=target_flange(bottom, self.tcp))
        home = pose_to_transform(self.home_pose)
        previous = target_flange(hover, self.tcp)
        for rotated in alignment_targets(hover, home[:3, :3]):
            target = target_flange(rotated, self.tcp)
            require_stage(self.config, self.plane, "Return alignment", previous, target, heights=self.heights)
            previous = target
        require_stage(self.config, self.plane, "Return home", previous, target_flange(home, self.tcp),
                      heights=self.heights)

    def center(self):
        initial_image, pose = self.observe()
        original_xy, axis, aspect = self.locate(initial_image, pose, "initial-target")
        current_tcp = pose_to_transform(pose)
        if not has_clearance(self.plane, current_tcp):
            raise RuntimeError(f"Start pose needs at least {MIN_CLEARANCE_MM} mm table clearance")
        hover = self.heights.observation_height_mm
        pose = self.move("Object hover observation", pose, self.tcp_target(pose, original_xy, hover))
        yaw = nearest_yaw(axis, pose)
        pose = self.align(pose, "Grasp alignment", yaw=yaw)
        alignment_image, pose = self.observe()
        corrected_xy, corrected_yaw, _ = self.locate(alignment_image, pose, "aligned-target")
        if np.linalg.norm(corrected_xy - original_xy) > 15:
            raise RuntimeError("Second RGB view disagrees with the initial target")
        # A corner ordering change can reverse the measured axis without moving the box.
        correction = (corrected_yaw - yaw + 90) % 180 - 90
        if abs(correction) > 15:
            if aspect > 1.15:
                raise RuntimeError("Two clear RGB views disagree on box orientation")
            pose = self.align(pose, "Grasp alignment", yaw=yaw + correction)
            alignment_image, pose = self.observe()
            verified_xy, verified_yaw, _ = self.locate(alignment_image, pose, "verified-target")
            if (np.linalg.norm(verified_xy - corrected_xy) > 15
                    or abs((verified_yaw - corrected_yaw + 90) % 180 - 90) > 15):
                raise RuntimeError("Third RGB view disagrees after resolving ambiguous box edges")
            corrected_xy = verified_xy
        self.check_return(pose, corrected_xy)
        pose = self.move("Grasp centering", pose, self.tcp_target(pose, corrected_xy, hover))
        # The alignment view may precede as much as 15 mm of lateral correction.
        centered_image, pose = self.observe()
        return corrected_xy, centered_image, pose

    def start_pose(self, initial):
        flange = pose_to_transform(initial["flange_pose_mm_deg"])
        require_grasp_motion(self.config, current=flange)
        start = flange @ self.tcp
        if not initial["state"]["enabled"] or initial["state"]["mode"] != 5:
            raise RuntimeError("Arm must be enabled and idle")
        if not has_clearance(self.plane, start):
            raise RuntimeError(f"Start pose needs at least {MIN_CLEARANCE_MM} mm table clearance")
        return transform_to_pose(start)

    def check_start(self):
        start = self.start_pose(runtime.stopped(self.hardware))
        status = self.hand_status()
        if (status["initialization_raw"] != 1 or status["grip_status_raw"] != 1
                or status["io_mode_raw"] != 0
                or status["configuration"]["target_position_raw"] != status["position_raw"]):
            raise RuntimeError(f"PGI must be initialized, idle and empty before starting: {status}")
        return start, status

    def pick(self, state):
        self.start_pose(runtime.current_arm(self.hardware, self.cancel))
        self.hardware.prepare_hand(self.cancel)
        _, status = self.check_start()
        if status["position_raw"] != 1000:
            self.hand_move(1000)
        state.update(hardware_session=self.hardware.session_id, gripper_session=self.hardware.gripper_session)
        xy, centered_image, pose = self.center()
        centered_digest = digest(centered_image)
        heights = self.heights
        pose = self.move("Pregrasp descent", pose, self.tcp_target(pose, xy, heights.pregrasp_height_mm))
        image, pose = self.observe()
        try:
            self.decide("pregrasp-check", [centered_image, image], "check.schema.json",
                   f"During the vertical descent, TCP clearance decreases from {heights.observation_height_mm:g} mm "
                   f"to {heights.pregrasp_height_mm:g} mm. The box top is about {self.height:g} mm high. "
                   "Locate the open fingers in the images and check that they straddle the box. "
                   "Check both views for obstacles such as clamps. Proceed only if the vertical path and both sides "
                   "of the box are visibly clear.")
        except _VisualRejection:
            runtime.check_cancel(self.cancel)
            self.move("Grasp clearance retreat", pose, self.tcp_target(pose, xy, heights.observation_height_mm))
            raise
        pose = self.move("Grasp descent", pose, self.tcp_target(pose, xy, heights.grasp_height_mm))
        before_lift, pose = self.observe()
        gripped = self.hand_move(0)
        if gripped["grip_status_raw"] != 2 or self.hand_status()["grip_status_raw"] != 2:
            raise RuntimeError("No stable object contact; do not lift")
        # After contact the pre-lift frame serves only as a reference for the next image.
        self.hardware.view_deadline = None
        pose = self.move("Lift object", pose, self.tcp_target(pose, xy, heights.lift_height_mm))
        after_lift, pose = self.observe()
        if self.hand_status()["grip_status_raw"] != 2:
            raise RuntimeError("Gripper lost contact during lift")
        self.decide("lift-check",
               [before_lift, after_lift], "check.schema.json",
               f"These images show the box before and after a {heights.lift_distance_mm:g} mm vertical lift. "
               "Distinguish the box from the gripper. Compare it with the fingers and fixed tabletop "
               "features in both views. Proceed only if the box visibly rises with the wrist "
               "relative to the table. Abort if the evidence is unclear.")
        # The wrist returns near this viewpoint after release.
        state.update(initial_image=str(centered_image), initial_sha256=centered_digest, xy=xy.tolist())
        return pose

    def place(self, state):
        pose = self.check_held_box(state)
        state.update(hardware_session=self.hardware.session_id, gripper_session=self.hardware.gripper_session)
        xy = np.asarray(state["xy"], dtype=float)
        initial_image = Path(state["initial_image"])
        if (not initial_image.is_file() or initial_image.suffix != ".png"
                or not initial_image.resolve().is_relative_to(self.run.parent.resolve())
                or digest(initial_image) != state["initial_sha256"]):
            raise RuntimeError("Initial observation is missing or changed")
        heights = self.heights
        pose = self.move("Place object", pose, self.tcp_target(pose, xy, heights.grasp_height_mm))
        if self.hand_status()["grip_status_raw"] != 2:
            raise RuntimeError("Gripper lost contact before release")
        released = self.hand_move(1000, releasing=True)
        if released["grip_status_raw"] != 1 or released["position_raw"] != 1000:
            raise RuntimeError("PGI did not reach its open state after placing")
        # A later retreat or image failure must not restore the pre-release contact.
        state["hand"] = released
        pose = self.move("Postplace retreat", pose, self.tcp_target(pose, xy, heights.pregrasp_height_mm))
        pose = self.move("Grasp clearance retreat", pose, self.tcp_target(pose, xy, heights.retreat_height_mm))
        final_image, pose = self.observe()
        self.decide("place-check", [initial_image, final_image], "check.schema.json",
               "The first image shows the initial box position. The second image is after "
               "returning the box and opening the gripper. Use fixed tabletop features to "
               "compare positions across viewpoints. Proceed only if the box is visibly "
               "resting on the tabletop near its initial location. Abort if unclear.")
        return pose

    def home(self, state):
        pose, status = self.check_start()
        if status["position_raw"] != 1000:
            raise RuntimeError("Return home requires the gripper to be fully open")
        state.update(hardware_session=self.hardware.session_id, gripper_session=self.hardware.gripper_session)
        home_orientation = pose_to_transform(self.home_pose)
        pose = self.align(pose, "Return alignment", orientation=home_orientation[:3, :3])
        pose = self.move("Return home", pose, self.home_pose)
        if self.hand_status()["grip_status_raw"] != 1:
            raise RuntimeError("Final gripper status is not empty")
        return pose

    def execute(self, action, state):
        self.hardware.before_command()
        if action != "home":
            model_api.credentials()
        pose = {"pick": self.pick, "place": self.place, "home": self.home}[action](state)
        runtime.check_cancel(self.cancel)
        pose, final_hand = self.checked_state()
        if (state["hardware_session"] != self.hardware.session_id
                or state["gripper_session"] != self.hardware.gripper_session):
            raise RuntimeError("Device session changed. Inspect the installation")
        if action == "pick":
            if final_hand["grip_status_raw"] != 2:
                raise RuntimeError("Box contact was lost before pick completed")
        elif final_hand["grip_status_raw"] != 1 or final_hand["position_raw"] != 1000:
            raise RuntimeError("Gripper is not fully open at action completion")
        self.hardware.before_command()
        runtime.check_cancel(self.cancel)
        state.update(pose=pose, hand=final_hand, fingerprint=self.fingerprint,
                     config_sha256=self.hardware.calibration[-1][0])
        self.record("complete", {"action": action, "tcp_mm_deg": pose,
                                  "speed_mm_s": self.config["motion"]["speed_mm_s"],
                                  "trace": str(self.run / "trace.json")})


def check_empty(settings_file, cancel, settings, task_id, guard):
    # Keep a valid return position until feedback shows the object is no longer held.
    with HardwareClient(settings_file, settings, task_id, guard, vision=False) as hardware:
        Cycle(settings_file, cancel, hardware, "home").check_start()
        runtime.check_cancel(cancel)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument("--action", choices=session.AFTER, required=True)
    parser.add_argument("--result", type=Path, required=True)
    args = parser.parse_args()
    cancel = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: cancel.set())
    signal.signal(signal.SIGTERM, lambda *_: cancel.set())
    with session.action_state(args.settings, args.action, run=args.result.parent.name,
                              check_empty=partial(check_empty, args.settings, cancel)) as (state, settings, guard):
        # Bind each explicit request to the live devices for its entire execution.
        with HardwareClient(args.settings, settings, state["task_id"], guard, vision=args.action != "home") as hardware:
            try:
                runtime.check_cancel(cancel)
                Cycle(args.settings, cancel, hardware, args.action).execute(args.action, state)
                runtime.check_cancel(cancel)
                try:
                    session.write(args.result, {"action": args.action, "task_id": state["task_id"],
                                                "detail": session.SUMMARY[args.action]}, exclusive=True)
                except FileExistsError:
                    if json.loads(args.result.read_text()) == {"action": args.action, "canceled": True}:
                        cancel.set()
                    raise
            except BaseException:
                # A canceled RPC alone cannot confirm that a device has stopped.
                runtime.stopped(hardware, strict=True)
                if cancel.is_set():
                    raise SystemExit(130)
                raise


if __name__ == "__main__":
    main()
