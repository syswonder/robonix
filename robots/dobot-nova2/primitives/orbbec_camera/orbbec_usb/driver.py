"""Typed MCP snapshots and lifecycle-owned USB acquisition."""
import asyncio
import json
import base64
import zlib

import cv2
import numpy as np
from pathlib import Path

from robonix_api import Primitive, Ok, Err
from orbbec_usb_mcp import (GetState_Request,GetState_Response,Snapshot_Request,Snapshot_Response,
                            CameraInfo_Request,CameraInfo_Response)
from .controller import Controller

ROOT = Path(__file__).resolve().parents[1]
provider = Primitive(id='robonix.primitive.orbbec.usb.camera',namespace='robonix/primitive/orbbec_camera',pkg_root=ROOT)
controller = None


from camera_pb2 import GetCameraImage_Request, GetCameraImage_Response
from camera_mcp import Capture_Request, Capture_Response, RGBD
from sensor_msgs_mcp import Image, CameraInfo
from std_msgs_mcp import Header
from builtin_interfaces_mcp import Time


def capture_response(frame, require_depth):
    meta = frame["metadata"]
    width, height = meta["width"], meta["height"]
    sec, ns = divmod(round(frame["captured_at_unix_s"] * 1e9), 10**9)
    header = Header(stamp=Time(sec=sec, nanosec=ns), frame_id="camera_color_optical_frame")
    color = cv2.imdecode(np.frombuffer(frame["jpeg"], np.uint8), cv2.IMREAD_COLOR)
    if color is None or color.shape != (height, width, 3):
        raise ValueError("INVALID_OBSERVATION: color image does not match the calibrated mode")
    images = RGBD(rgb=Image(header=header, height=height, width=width, encoding="bgr8",
                            step=3*width, data=color.tobytes()))
    uncertainty = frame["timestamp_uncertainty_s"]
    if require_depth:
        depth = meta.get("rgbd")
        if depth is None:
            raise ValueError("MISSING_CAPABILITY: registered depth is unavailable")
        size = height * width * 4
        decoder = zlib.decompressobj()
        payload = decoder.decompress(base64.b64decode(depth["data"], validate=True), size+1)
        if len(payload) != size or not decoder.eof or decoder.unused_data:
            raise ValueError("INVALID_DEPTH: incorrect depth buffer")
        images.depth = Image(header=header, height=height, width=width, encoding="32FC1",
                             step=4*width, data=payload)
        uncertainty += abs(depth["captured_at_unix_s"] - meta["captured_at"])
    k = np.asarray(meta["K"], float).reshape(3, 3)
    info = CameraInfo(header=header, width=width, height=height, k=k.ravel().tolist(),
                      distortion_model="plumb_bob", d=[0.0]*5, r=np.eye(3).ravel().tolist(),
                      p=np.column_stack((k, np.zeros(3))).ravel().tolist())
    return Capture_Response(ok=True, sensor_id=str(meta.get("serial", "camera")),
                            sample_id=str(frame["frame_id"]), calibration_revision=frame["camera_key"],
                            images=images, camera_info=info, depth_valid=require_depth,
                            timestamp_uncertainty_s=uncertainty, age_s=frame["age_s"])


@provider.grpc("robonix/primitive/camera/snapshot")
def rgb_snapshot(request: GetCameraImage_Request, context) -> GetCameraImage_Response:
    """Standard RGB-only RPC, distinct from the vendor JPEG diagnostics."""
    import grpc
    from google.protobuf.json_format import ParseDict

    try:
        if controller is None:
            raise RuntimeError("DEVICE_NOT_READY")
        rgb = capture_response(controller.frame(), False).images.rgb
        return ParseDict({"image": rgb.to_dict()}, GetCameraImage_Response())
    except Exception as error:
        context.abort(grpc.StatusCode.UNAVAILABLE, str(error))


@provider.mcp("robonix/primitive/camera/capture")
async def capture(req: Capture_Request) -> Capture_Response:
    """Acquire a typed rectified sample; no robot state or planar grasp assumptions."""
    try:
        if controller is None:
            raise RuntimeError("DEVICE_NOT_READY")
        frame = await asyncio.to_thread(controller.frame)
        return await asyncio.to_thread(capture_response, frame, req.require_depth)
    except Exception as error:
        return Capture_Response(ok=False, message=str(error))


async def invoke(response, method):
    try:
        if controller is None:raise RuntimeError('Camera provider not initialized')
        data = await asyncio.to_thread(getattr(controller,method))
        return response(ok=True,message='Live Orbbec SDK USB camera; no robot actions',
                        result_json=json.dumps(data,ensure_ascii=False,allow_nan=False))
    except Exception as error:
        return response(ok=False,message=str(error),result_json='{}')


@provider.mcp('robonix/primitive/orbbec_camera/get_state')
async def get_state(req:GetState_Request)->GetState_Response:
    """Read Orbbec USB camera connected/freshness, frame ID, serial, original resolution, intrinsics and calibration fingerprint. No robot or gripper commands. Does not return large image bytes."""
    return await invoke(GetState_Response,'state')


@provider.mcp('robonix/primitive/orbbec_camera/snapshot')
async def snapshot(req:Snapshot_Request)->Snapshot_Response:
    """Read latest fresh Orbbec color frame as original-resolution undistorted JPEG in result_json.jpeg_base64, with camera_key, intrinsics and frame ID. Consumers must validate against calibration. No HTTP camera service, no depth, no robot movement."""
    return await invoke(Snapshot_Response,'snapshot')


@provider.mcp('robonix/primitive/orbbec_camera/camera_info')
async def camera_info(req:CameraInfo_Request)->CameraInfo_Response:
    """Read live Orbbec color intrinsics K/D, serial, format, resolution and undistorted coordinate convention. No image bytes or robot movement. Depth is disabled for planar fixed-height grasp."""
    return await invoke(CameraInfo_Response,'camera_info')


@provider.on_init
def initialize(config):
    global controller
    try:
        controller = Controller(config,ROOT)
        return Ok()
    except Exception as error:return Err(str(error))


@provider.on_activate
def activate():
    try:
        if controller is None:raise RuntimeError('Initialize first')
        controller.start()
        return Ok()
    except Exception as error:return Err(str(error))


@provider.on_deactivate
def deactivate():
    if controller:controller.close()
    return Ok()


@provider.on_shutdown
def shutdown():
    global controller
    if controller:controller.close()
    controller = None
    return Ok()


if __name__ == '__main__':provider.run()
