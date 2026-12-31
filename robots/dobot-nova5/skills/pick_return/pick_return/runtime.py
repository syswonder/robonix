# SPDX-License-Identifier: MulanPSL-2.0
"""Call deployed capabilities without creating hardware providers."""
import json
import time

import camera_pb2
import geometry_msgs_pb2
import gripper_pb2
import grpc
import numpy as np
from scipy.spatial.transform import Rotation

from handeye.capture import motion_idle, require_capture_idle
from handeye.geometry import pose_to_transform, target_flange, transform_to_pose, validate_transform
from handeye.grasp import GraspHeights, require_grasp_motion, require_stage
from handeye.workflow import MAX_MOVE_TIMEOUT_S, tcp_transform
from nova5_wrist import FRAME, capture_sample, snapshot_metadata
from pgi_hand.motion import opening_width_m


class CycleCanceled(RuntimeError):
    """A cancellation request prevented further workflow steps."""


def check_cancel(cancel):
    if cancel.is_set():
        raise CycleCanceled("Cycle canceled; no further command will be submitted")


def await_call(call, cancel):
    try:
        while True:
            check_cancel(cancel)
            try:
                return call.result(timeout=.05)
            except grpc.FutureTimeoutError:
                pass
    except BaseException:
        call.cancel()
        raise


def current_arm(client, cancel):
    check_cancel(cancel)
    sample = client.capture_feedback()[0]
    state = sample["state"]
    if not state["enabled"] or not motion_idle(state):
        raise RuntimeError("Arm must be enabled and idle with joint speeds within limits")
    return sample


def stopped(client, timeout=10, *, strict=False):
    """The arm provider owns stop confirmation. Recheck both devices after it releases the operation."""
    deadline = time.monotonic() + timeout
    client.wait_idle(deadline)
    while time.monotonic() < deadline:
        hand = client.hand_status()
        if hand["grip_status_raw"] in (1, 2):
            client.wait_idle(deadline)
            sample = client.capture_feedback()[0]
            require_capture_idle(sample["state"])
            if not strict or (motion_idle(sample["state"]) and time.monotonic() < deadline):
                return {**sample, "hand": hand}
        time.sleep(.02)
    raise RuntimeError("Remote devices did not confirm a stop")


def observe(client, output, tcp, image_size, cancel):
    import cv2

    check_cancel(cancel)
    camera = client.connect("robonix/primitive/camera/snapshot")
    call = camera.GetCameraImage.future(camera_pb2.GetCameraImage_Request(), timeout=40)
    image = await_call(call, cancel).image
    metadata = call.trailing_metadata() or ()
    for key, expected in snapshot_metadata(client.session_id, *client.calibration[-1]):
        if not expected or [v for k, v in metadata if k == key] != [expected]:
            raise ValueError("Wrist capture session or calibration mismatch")
    sample = capture_sample(metadata)
    flange = validate_transform(sample["T_base_flange"])
    sample["status"] = client.capture_feedback()[0]["state"]
    check_cancel(cancel)
    if (image.encoding != "bgr8" or image.header.frame_id != FRAME
            or [image.width, image.height] != list(image_size)
            or image.step != image.width * 3 or len(image.data) != image.height * image.step):
        raise ValueError("Camera image does not match the calibrated RGB layout")
    frame = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.width, 3)
    if not cv2.imwrite(str(output), frame):
        raise RuntimeError("Could not save the captured RGB image")
    return output, transform_to_pose(flange @ tcp), sample


def hand_move(client, target, cancel, *, releasing=False):
    if type(target) is not int or target not in (0, 1000):
        raise ValueError("Invalid gripper target")
    check_cancel(cancel)
    info = client.connect("robonix/primitive/gripper/info")
    metadata = await_call(info.GetGripperInfo.future(gripper_pb2.GetGripperInfo_Request(), timeout=3), cancel)
    if not metadata.ok:
        raise RuntimeError(f"Gripper metadata unavailable: {metadata.message}")
    if (not metadata.opening_width_range_valid
            or metadata.min_opening_width_m != client.pgi.min_opening_width_m
            or metadata.max_opening_width_m != client.pgi.max_opening_width_m):
        raise RuntimeError("PGI opening range differs from the calibrated endpoints")
    gripper = client.connect("robonix/primitive/gripper/move")
    state = client.hand_status()
    opening = target == 1000
    if not opening and (state["position_raw"] != 1000 or state["grip_status_raw"] != 1):
        raise RuntimeError("Closing requires a fully open, empty gripper")
    if opening and state["grip_status_raw"] != (2 if releasing else 1):
        raise RuntimeError("Unexpected contact state before opening")
    deadline = time.monotonic() + 90
    if state["position_raw"] != target:
        client.check_installation()
        current_arm(client, cancel)
        client.check_view()
        check_cancel(cancel)
        if time.monotonic() >= deadline:
            raise RuntimeError("Gripper operation timed out")
        request = gripper_pb2.Move_Request(opening_width_m=opening_width_m(target, client.pgi))
        print("hand_command", json.dumps({"target_raw": target}), flush=True)
        response = await_call(gripper.Move.future(request, timeout=7, metadata=client.metadata), cancel)
        if not response.ok:
            raise RuntimeError(f"Gripper rejected the target: {response.message}")
        # The reply confirms the write. The provider keeps observing until motion finishes.
        client.wait_idle(min(deadline, time.monotonic() + 5), cancel)
        check_cancel(cancel)
        state = client.hand_status()
        client.check_installation()
    if time.monotonic() >= deadline:
        raise RuntimeError("Gripper operation timed out")
    if state["configuration"]["target_position_raw"] != target:
        raise RuntimeError("PGI target readback changed")
    current = state["position_raw"]
    if opening:
        if state["grip_status_raw"] != 1 or current != target:
            raise RuntimeError("PGI did not fully open")
    elif state["grip_status_raw"] != 2 or not target <= current <= 1000:
        raise RuntimeError("Gripper did not confirm contact at or before the closing limit")

    for _ in range(2):
        if cancel.wait(.12):
            check_cancel(cancel)
        confirmed = client.hand_status()
        if (confirmed["grip_status_raw"] != state["grip_status_raw"]
                or abs(confirmed["position_raw"] - current) > (0 if opening else 2)
                or confirmed["configuration"] != state["configuration"]):
            raise RuntimeError("Gripper contact or opening did not remain stable")
    current_arm(client, cancel)
    return confirmed


def move(client, config, plane, purpose, start_tcp_pose, target_tcp_pose, cancel, heights=GraspHeights()):
    check_cancel(cancel)
    tcp = tcp_transform(config)
    expected_tcp = pose_to_transform(start_tcp_pose)
    target_tcp = pose_to_transform(target_tcp_pose)
    expected, target = target_flange(expected_tcp, tcp), target_flange(target_tcp, tcp)
    require_stage(config, plane, purpose, expected, target, heights=heights)
    arm = client.connect("robonix/primitive/arm/pos_command")
    grip = client.hand_status()
    holding = purpose in ("Lift object", "Place object")
    if (grip["grip_status_raw"] != (2 if holding else 1)
            or (not holding and grip["position_raw"] != 1000)):
        raise RuntimeError("Gripper state does not match the planned arm motion")
    actual = pose_to_transform(client.capture_feedback()[0]["flange_pose_mm_deg"])
    require_stage(config, plane, purpose, actual, target, heights=heights)
    quaternion = Rotation.from_matrix(target_tcp[:3, :3]).as_quat()
    xyz = target_tcp[:3, 3] / 1000
    message = geometry_msgs_pb2.Pose(
        position=geometry_msgs_pb2.Point(x=xyz[0], y=xyz[1], z=xyz[2]),
        orientation=geometry_msgs_pb2.Quaternion(
            x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3]))
    client.before_command()
    check_cancel(cancel)
    # The provider owns motion timing. Leave room for its preflight and Stop reply.
    call = arm.PosCommand.future(iter([message]), timeout=MAX_MOVE_TIMEOUT_S + 15, metadata=client.metadata)
    await_call(call, cancel)
    arrived = stopped(client)
    check_cancel(cancel)
    if not arrived["state"]["enabled"] or arrived["state"]["mode"] != 5:
        raise RuntimeError("Arm is not enabled at arrival")
    measured = pose_to_transform(arrived["flange_pose_mm_deg"])
    require_grasp_motion(config, current=measured)
    return transform_to_pose(measured @ tcp)
