# Description: shared camera-side pieces — frame source interface, undistortion wrapper, JPEG encoding.
# (Ported from agilex common/camera.py; the concrete camera class is injected by this deployment, see station/vision/orb.py.)
from typing import Protocol

import cv2
import numpy as np


class FrameSource(Protocol):
    """Frame source interface: each deployment's camera class satisfies it (get_frames returns {"color": bgr})."""

    def get_frames(self) -> dict: ...

    def close(self) -> None: ...


class UndistortCamera:
    """Wrap any camera with undistortion (K/D from intrinsics calibration artifacts).

    Not modifying the camera class keeps "capture" and "distortion correction" separate: intrinsics calibration
    itself needs the raw image and must not use this layer. Hand-eye calibration must use it — inputs must match runtime.
    """

    def __init__(self, cam: FrameSource, k_path, d_path):
        self._cam = cam
        self.K = np.load(k_path)
        self.D = np.load(d_path)

    def get_frames(self) -> dict:
        frames = self._cam.get_frames()
        if frames.get("color") is not None:
            frames["color"] = cv2.undistort(frames["color"], self.K, self.D)
        return frames

    def close(self) -> None:
        self._cam.close()


def encode_jpeg(frame: np.ndarray, quality: int = 70) -> bytes | None:
    """Encode one frame as JPEG (all pages' MJPEG streams go through it)."""
    ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    return buf.tobytes() if ok else None


def mjpeg_stream(frames_fn, fps: float = 25.0):
    """Turn a "get current frame" callback into an MJPEG multipart stream (generator for Flask Response).

    Args:
        frames_fn: no-arg callback returning a BGR frame or None (None = no frame this tick, skip).
        fps: maximum frames pushed per second.
    """
    import time

    interval = 1.0 / max(1.0, float(fps))
    while True:
        frame = frames_fn()
        if frame is None:
            time.sleep(interval)
            continue
        jpg = encode_jpeg(frame)
        if jpg is not None:
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
        time.sleep(interval)
