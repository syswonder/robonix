# SPDX-License-Identifier: MulanPSL-2.0
"""Calibrated stationary RGB snapshots for Nova5."""
import asyncio
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

import builtin_interfaces_mcp
import camera_mcp
import camera_pb2
import grpc
import sensor_msgs_mcp
import sensor_msgs_pb2
import std_msgs_mcp
from nova5_wrist import FRAME, capture_metadata, snapshot_metadata
from nova5_wrist.calibration import load_calibration
from orbbec_camera.images import to_jpeg
from robonix_api import Err, Ok, Primitive


camera = Primitive(id="nova5_wrist_rgb", namespace="robonix/primitive/camera")
CAPTURE_TIMEOUT_S = 35
_lock = threading.Lock()
_active = threading.Event()
_command = None
_process = None
_temporary = None


@camera.on_init
def initialize(config):
    global _command
    with _lock:
        if _active.is_set() or _process is not None:
            return Err("Deactivate the camera before changing configuration")
        _command = None
        path = config.get("calibration_config")
        provider = config.get("arm_provider_id", "nova5_arm")
        if not isinstance(path, str) or not Path(path).is_absolute():
            return Err("calibration_config must be an absolute JSON path")
        if not isinstance(provider, str) or not provider.strip():
            return Err("arm_provider_id must name the arm instance")
        try:
            signature = load_calibration(Path(path))[-1]
        except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError):
            return Err("Check calibration_config and its calibration files")
        _command = [sys.executable, "-B", "-m", "wrist_rgb.capture_rgb", path, provider, *signature]
    return Ok()


@camera.on_activate
def activate():
    with _lock:
        if _command is None or _process is not None:
            return Err("Initialize the camera and complete deactivation before activating")
        _active.set()
    return Ok()


def _release():
    global _process, _temporary
    _process = None
    if _temporary is not None:
        _temporary.cleanup()
        _temporary = None


@camera.on_deactivate
def deactivate():
    _active.clear()
    deadline = time.monotonic() + CAPTURE_TIMEOUT_S
    if not _lock.acquire(timeout=CAPTURE_TIMEOUT_S):
        return Err("RGB capture has not exited")
    try:
        if _process is not None:
            try:
                _process.wait(timeout=max(0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                return Err("RGB capture still owns the camera")
        _release()
        return Ok()
    finally:
        _lock.release()


@camera.on_shutdown
def shutdown():
    return deactivate()


def _read_image(output, context=None):
    metadata = json.loads((output / "capture.json").read_text())
    data = (output / "rgb.bgr").read_bytes()
    width, height = metadata["width"], metadata["height"]
    if width <= 0 or height <= 0 or len(data) != width * height * 3:
        raise ValueError("Incomplete RGB frame")
    image = sensor_msgs_pb2.Image(
        height=height, width=width, encoding="bgr8", step=width * 3, data=data
    )
    # Host receipt time is diagnostic only. No synchronized exposure stamp.
    image.header.frame_id = FRAME
    if context is not None:
        context.set_trailing_metadata(snapshot_metadata(
            metadata["session_id"], metadata["config_sha256"], metadata["setup_sha256"],
        ) + (capture_metadata(metadata["sample"]),))
    return image


def _preview(image):
    data, width, height = to_jpeg(image, max_width=0, quality=90)
    return sensor_msgs_mcp.Image(
        header=std_msgs_mcp.Header(
            stamp=builtin_interfaces_mcp.Time(sec=0, nanosec=0), frame_id=FRAME
        ),
        height=height, width=width, encoding="jpeg", step=len(data), data=data,
    )


def _run_worker(context):
    global _process, _temporary
    _temporary = tempfile.TemporaryDirectory(prefix="nova5-rgb-")
    output = Path(_temporary.name)
    try:
        _process = subprocess.Popen(_command, stdout=subprocess.DEVNULL, cwd=output)
        if _process.wait(timeout=CAPTURE_TIMEOUT_S) or not _active.is_set():
            raise RuntimeError("RGB capture failed or was deactivated")
        return _read_image(output, context)
    except subprocess.TimeoutExpired:
        _active.clear()
        raise RuntimeError("RGB capture timed out. Complete deactivation before retrying") from None
    finally:
        # A timed-out SDK process retains its camera and files until deactivation.
        if _active.is_set() and (_process is None or _process.poll() is not None):
            _release()


def capture(*, jpeg=False, context=None):
    if not _lock.acquire(blocking=False):
        raise RuntimeError("RGB capture is already running")
    try:
        if not _active.is_set() or _process is not None:
            raise RuntimeError("Camera is inactive or requires deactivation")
        image = _run_worker(context)
        if jpeg:
            image = _preview(image)
        if not _active.is_set():
            raise RuntimeError("Camera was deactivated during capture")
        return image
    finally:
        _lock.release()


@camera.grpc("robonix/primitive/camera/snapshot")
def snapshot(request, context):
    try:
        image = capture(context=context)
    except (RuntimeError, OSError, ValueError, KeyError, subprocess.SubprocessError):
        context.abort(grpc.StatusCode.UNAVAILABLE, "Stationary wrist RGB capture unavailable")
    if not context.is_active():
        context.abort(grpc.StatusCode.CANCELLED, "Snapshot cancelled")
    return camera_pb2.GetCameraImage_Response(image=image)


@camera.mcp("robonix/primitive/camera/snapshot")
async def snapshot_for_pilot(request: camera_mcp.GetCameraImage_Request) -> sensor_msgs_mcp.Image:
    """Give Pilot a JPEG of the stationary Nova5 work surface."""
    return await asyncio.to_thread(capture, jpeg=True)


if __name__ == "__main__":
    camera.run()
