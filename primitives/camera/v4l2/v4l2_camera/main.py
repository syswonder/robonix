# SPDX-License-Identifier: MulanPSL-2.0
"""Standard gRPC snapshot, JPEG sensor_msgs/Image, no depth or ROS dependency."""
import threading

import cv2
import grpc
from robonix_api import Primitive, Ok, Err

provider = Primitive(id="v4l2_camera", namespace="robonix/primitive/camera")

import camera_pb2
import sensor_msgs_pb2
import std_msgs_pb2
import builtin_interfaces_pb2
from v4l2_camera.camera import CameraConfig, V4L2Camera

_camera = None
_lock = threading.Lock()


@provider.grpc("robonix/primitive/camera/snapshot")
def snapshot(request, context):
    with _lock:
        if _camera is None:
            context.abort(grpc.StatusCode.FAILED_PRECONDITION, "Camera is not initialized")
        try:
            bgr, stamp_ns = _camera.snapshot()
            cfg = _camera.config
        except RuntimeError as exc:
            context.abort(grpc.StatusCode.UNAVAILABLE, str(exc))
    ok, jpeg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, cfg.jpeg_quality])
    if not ok:
        context.abort(grpc.StatusCode.INTERNAL, "JPEG encoding failed")
    data = jpeg.tobytes()
    return camera_pb2.GetCameraImage_Response(image=sensor_msgs_pb2.Image(
        header=std_msgs_pb2.Header(stamp=builtin_interfaces_pb2.Time(
            sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000), frame_id=cfg.frame_id),
        height=bgr.shape[0], width=bgr.shape[1], encoding="jpeg",
        is_bigendian=0, step=len(data), data=data))


@provider.on_init
def init(config):
    global _camera
    with _lock:
        if _camera is not None:
            return Err("Camera already initialized; shut down before reinitializing")
        cam = None
        try:
            cfg = CameraConfig.parse(config or {})
            cam = V4L2Camera(cfg)
            cam.start()
            _camera = cam
        except Exception as exc:
            if cam is not None:
                cam.close()
            return Err(str(exc))
    return Ok()


@provider.on_shutdown
def shutdown():
    global _camera
    with _lock:
        cam, _camera = _camera, None
        if cam is not None:
            cam.close()
    return Ok()


if __name__ == "__main__":
    try:
        provider.run()
    finally:
        shutdown()
