# SPDX-License-Identifier: Apache-2.0
import asyncio
import logging
import os
import subprocess
import threading
import time
import uuid
from pathlib import Path

from builtin_interfaces_mcp import Time
from camera_mcp import (
    RGBD,
    Capture_Request,
    Capture_Response,
    GetCameraImage_Request,
    GetCameraImage_Response,
)
from robonix_api import Err, Ok, Primitive
from robonix_api.ros import RosBackend
from sensor_msgs_mcp import CameraInfo, Image
from std_msgs_mcp import Header

from .driver import Stream, stamp_ns
from .images import calibrated_rgb, rectified_depth, to_jpeg
from .launch_config import launch_args, normalize

log = logging.getLogger(__name__)
NS = "robonix/primitive/camera"
camera = Primitive(
    id=os.getenv("RBNX_INSTANCE_NAME", "orbbec_camera"),
    namespace=NS,
    pkg_root=Path(__file__).resolve().parents[1],
)
stop = threading.Event()
worker = stream = None


@camera.on_init
def init(config):
    global cfg, args
    try:
        cfg = normalize(config or {})
        args = launch_args(cfg)
        return Ok()
    except (ValueError, TypeError) as exc:
        return Err(str(exc))


def launch():
    global stream
    stream = Stream(cfg)
    stream.start(args)
    deadline = time.monotonic() + cfg["sentinel_timeout_s"]
    while not stop.wait(0.05):
        if stream.proc.poll() is not None:
            raise RuntimeError(
                f"Orbbec process exited with {stream.proc.returncode} ({stream.diagnostic})"
            )
        if stream.check_ready():
            return
        if time.monotonic() >= deadline:
            raise TimeoutError(
                f"waiting for RGB, CameraInfo, enabled depth or identity. Received {list(stream.frames)} ({stream.diagnostic})"
            )
    raise RuntimeError("camera stopped")


def watchdog():
    next_attempt = 0
    while not stop.is_set():
        warned = False
        while not stop.wait(0.5):
            if stream.proc.poll() is not None or stream.stalled():
                log.warning("Orbbec stopped or stalled, restarting")
                break
            if not stream.publish_transform() and not warned:
                log.warning(
                    "No TF from %s to %s yet", cfg["cam_frame"], cfg["base_frame"]
                )
                warned = True
        while not stop.is_set():
            try:
                stream.close()
            except Exception:
                log.exception("Camera release failed, refusing duplicate launch")
                stop.wait(cfg["restart_retry_s"])
                continue
            if stop.wait(max(0, next_attempt - time.monotonic())):
                return
            try:
                launch()
                next_attempt = time.monotonic() + cfg["restart_cooldown_s"]
                break
            except Exception:
                log.exception("Camera restart failed")
                next_attempt = time.monotonic() + cfg["restart_retry_s"]


@camera.on_activate
def activate():
    global worker
    stop.clear()
    try:
        if args[1] == "launch":
            result = subprocess.run(
                args[:4] + ["--show-args"],
                capture_output=True,
                text=True,
                timeout=10,
                check=True,
            )
            for arg in args[4:]:
                name = arg.split(":=")[0]
                if f"'{name}'" not in result.stdout:
                    raise ValueError(f"{args[3]} does not expose {name}")
        launch()
        for kind in ("rgb", "depth", "camera_info", "intrinsics", "extrinsics"):
            if kind == "depth" and not cfg["enable_depth"]:
                continue
            qos = "latched" if kind in ("intrinsics", "extrinsics") else "best_effort"
            camera.declare_ros2_topic(
                f"{NS}/{kind}", topic=cfg[kind + "_topic"], qos=qos
            )
        worker = threading.Thread(target=watchdog, daemon=True)
        worker.start()
        return Ok()
    except Exception as exc:  # noqa: BLE001 - return lifecycle or RPC errors
        deactivate()
        return Err(str(exc))


@camera.on_deactivate
def deactivate():
    global stream, worker
    stop.set()
    if worker:
        worker.join()
        worker = None
    if stream:
        stream.close()
        stream = None
    return Ok()


@camera.on_shutdown
def shutdown():
    deactivate()
    RosBackend.get().shutdown()
    return Ok()


def header(msg):
    stamp = msg.header.stamp
    return Header(
        stamp=Time(sec=stamp.sec, nanosec=stamp.nanosec), frame_id=msg.header.frame_id
    )


def check_current(current):
    if current is not stream or not current.ready:
        raise RuntimeError("camera restarted during capture")


def preview(kind):
    current = stream
    if current is None:
        raise RuntimeError("camera inactive")
    msg = current.sample(kind)[0]
    data, w, h = to_jpeg(
        msg,
        max_width=cfg["snapshot_max_width"],
        quality=cfg["snapshot_jpeg_quality"],
        max_depth_m=cfg["snapshot_max_depth_m"],
    )
    check_current(current)
    return GetCameraImage_Response(
        image=Image(
            header=header(msg),
            width=w,
            height=h,
            encoding="jpeg",
            step=len(data),
            data=data,
        )
    )


@camera.mcp(NS + "/snapshot")
async def snapshot(msg: GetCameraImage_Request) -> GetCameraImage_Response:
    """Return the latest color JPEG."""
    return await asyncio.to_thread(preview, "rgb")


@camera.mcp(NS + "/depth_snapshot")
async def depth_snapshot(msg: GetCameraImage_Request) -> GetCameraImage_Response:
    """Return a grayscale depth preview. Use capture for distances."""
    return await asyncio.to_thread(preview, "depth")


def capture_sample(require_depth):
    current = stream
    if current is None or not current.key:
        raise RuntimeError("camera identity unavailable")
    rgb, info, depth, skew = current.sample("rgb", require_depth)
    if info.distortion_model not in ("plumb_bob", "rational_polynomial") or len(
        info.d
    ) not in (4, 5, 8, 12, 14):
        raise ValueError("unsupported camera distortion")
    stamp = stamp_ns(rgb)
    if not -cfg["timestamp_uncertainty_s"] <= (time.time_ns() - stamp) / 1e9 <= 1:
        raise ValueError("stale or non-Unix camera stamp")
    k, d = list(info.k), list(info.d)
    data, w, h = calibrated_rgb(rgb, k=k, d=d)
    geometry = {"header": header(rgb), "width": w, "height": h}
    images = RGBD(rgb=Image(**geometry, encoding="rgb8", step=w * 3, data=data))
    if require_depth:
        images.depth = Image(
            **geometry, encoding="32FC1", step=w * 4, data=rectified_depth(depth, k, d)
        )
    rectified = CameraInfo(
        **geometry,
        k=k,
        d=[0.0] * 5,
        distortion_model="plumb_bob",
        r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        p=[*k[:3], 0.0, *k[3:6], 0.0, *k[6:], 0.0],
    )
    check_current(current)
    return Capture_Response(
        ok=True,
        sensor_id=cfg["camera_name"],
        sample_id=uuid.uuid4().hex,
        calibration_revision=current.key,
        images=images,
        depth_valid=require_depth,
        camera_info=rectified,
        timestamp_uncertainty_s=cfg["timestamp_uncertainty_s"] + skew,
        age_s=max(0, (time.time_ns() - stamp) / 1e9),
    )


@camera.mcp(NS + "/capture")
async def capture(msg: Capture_Request) -> Capture_Response:
    """Capture rectified RGB with optional registered axial depth in metres."""
    try:
        return await asyncio.to_thread(capture_sample, msg.require_depth)
    except Exception as exc:  # noqa: BLE001 - return lifecycle or RPC errors
        return Capture_Response(ok=False, message=str(exc))


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    try:
        camera.run()
    finally:
        shutdown()
