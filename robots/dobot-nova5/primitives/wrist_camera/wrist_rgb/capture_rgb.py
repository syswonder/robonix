# SPDX-License-Identifier: MulanPSL-2.0
"""Pair a fresh RGB frame with measured Nova5 flange feedback."""
import argparse
from pathlib import Path
import time

import numpy as np
from handeye.camera import Camera
from handeye.capture import motion_idle
from handeye.geometry import pose_to_transform, validate_transform
from handeye.workflow import check_camera_identity, pose_distance, save_json
from nova5_wrist.calibration import load_calibration

from .feedback import arm_feedback


def _idle_pose(row):
    if not motion_idle(row["state"]):
        raise ValueError("Arm is not idle for capture")
    if not 0 < row["received_at"] <= time.monotonic():
        raise ValueError("Invalid host feedback time")
    return pose_to_transform(row["flange_pose_mm_deg"])


def _snapshot(camera, arm, deadline):
    def check_deadline():
        if time.monotonic() >= deadline:
            raise TimeoutError("Wrist capture exceeded its deadline")

    first = arm.read_idle()[0]
    start = _idle_pose(first)
    # Discard queued frames before requesting a new one. The SDK clock is not
    # synchronized with the host clock used by the arm.
    check_deadline()
    while camera.handle.wait_for_frames(1) is not None:
        check_deadline()
    frame, stamp = camera.read()
    received = time.monotonic()
    check_deadline()
    if frame.dtype != np.uint8 or frame.shape != (camera.config["height"], camera.config["width"], 3):
        raise ValueError("Expected native BGR pixels")

    # Sequence is only a cursor. Keep motion and fault reports during the read.
    last = first
    samples = 1
    moved = rotated = 0.0
    while True:
        check_deadline()
        rows = arm.read_idle(last["sequence"])
        for row in rows:
            flange = _idle_pose(row)
            distance, angle = pose_distance(start, flange)
            moved = max(moved, distance)
            rotated = max(rotated, angle)
            samples += 1
        if rows:
            last = rows[-1]
            if last["received_at"] >= received:
                break
        time.sleep(0.005)
    check_deadline()
    return frame, {
        "T_base_flange": flange.tolist(), "robot_pose_source": "feedback",
        "host_frame_received_at": stamp,
        "camera_timestamp_diagnostics": dict(camera.last_frame_metadata),
        "capture_stability": {
            "duration_s": last["received_at"] - first["received_at"],
            "feedback_samples": samples, "max_translation_from_start_mm": moved,
            "max_rotation_from_start_deg": rotated,
        },
    }


def acquire(path, provider, expected):
    config, intrinsic, handeye, signature = load_calibration(path)
    if signature != expected:
        raise ValueError("Calibration changed since initialization")
    serial = intrinsic["camera_identity"]["serial"]
    deadline = time.monotonic() + 30
    with arm_feedback(provider) as arm, Camera(dict(config["camera"], serial=serial)) as camera:
        check_camera_identity(camera, intrinsic)
        frame, sample = _snapshot(camera, arm, deadline)
    if load_calibration(path)[-1] != signature:
        raise ValueError("Calibration changed during capture")
    # Actual User0/Tool0 flange, never the active TCP or the commanded pose.
    base_camera = np.asarray(sample["T_base_flange"]) @ np.asarray(handeye["T_flange_camera"])
    sample["T_base_camera"] = validate_transform(base_camera).tolist()
    return frame, {"sample": sample, "session_id": arm.session_id,
                   "config_sha256": signature[0], "setup_sha256": signature[1],
                   "width": frame.shape[1], "height": frame.shape[0]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("provider")
    parser.add_argument("signature", nargs=2)
    args = parser.parse_args()
    try:
        pixels, metadata = acquire(args.config, args.provider, tuple(args.signature))
    except Exception as error:
        # SDK errors can include device serials and installation paths.
        raise SystemExit(f"Stationary RGB capture failed ({type(error).__name__})") from None
    Path("rgb.bgr").write_bytes(pixels.tobytes())
    save_json("capture.json", metadata)
