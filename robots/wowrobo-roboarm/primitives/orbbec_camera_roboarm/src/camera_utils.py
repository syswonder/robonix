"""Convert SDK color-frame buffers into OpenCV BGR images."""

import logging

import cv2
import numpy as np
from pyorbbecsdk import OBFormat

log = logging.getLogger(__name__)


def frame_to_bgr_image(frame):
    width, height = frame.get_width(), frame.get_height()
    kind = frame.get_format()
    data = np.frombuffer(frame.get_data(), dtype=np.uint8)
    if kind == OBFormat.MJPG:
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    if kind == OBFormat.BGR:
        return data.reshape(height, width, 3).copy()
    if kind == OBFormat.RGB:
        return cv2.cvtColor(data.reshape(height, width, 3), cv2.COLOR_RGB2BGR)
    packed = {OBFormat.YUYV: cv2.COLOR_YUV2BGR_YUY2, OBFormat.UYVY: cv2.COLOR_YUV2BGR_UYVY}
    planar = {OBFormat.I420: cv2.COLOR_YUV2BGR_I420, OBFormat.NV12: cv2.COLOR_YUV2BGR_NV12, OBFormat.NV21: cv2.COLOR_YUV2BGR_NV21}
    if kind in packed:
        return cv2.cvtColor(data.reshape(height, width, 2), packed[kind])
    if kind in planar:
        return cv2.cvtColor(data.reshape(height * 3 // 2, width), planar[kind])
    log.error("Unsupported color format: %s", kind)
    return None
