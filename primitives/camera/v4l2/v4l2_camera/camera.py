# SPDX-License-Identifier: MulanPSL-2.0
"""Continuously drain the USB video stream; expose a fresh mono frame or one eye."""
from __future__ import annotations

import glob
import math
import threading
import time
from dataclasses import dataclass

import cv2


@dataclass(frozen=True)
class CameraConfig:
    device: str = "auto"
    stereo: bool = True
    eye: str = "left"
    width: int = 640
    height: int = 480
    fps: int = 30
    fourcc: str = "MJPG"
    frame_id: str = "camera"
    jpeg_quality: int = 85
    startup_timeout: float = 5.0
    max_frame_age: float = 1.0

    @classmethod
    def parse(cls, values):
        unknown = set(values) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"Unknown config keys: {sorted(unknown)}")
        cfg = cls(**values)
        for name in ("width", "height", "fps", "jpeg_quality"):
            value = getattr(cfg, name)
            if type(value) is not int or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if type(cfg.stereo) is not bool:
            raise ValueError("stereo must be true or false")
        for name in ("startup_timeout", "max_frame_age"):
            value = getattr(cfg, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if cfg.jpeg_quality > 100 or cfg.eye not in ("left", "right"):
            raise ValueError("eye must be left/right; jpeg_quality must be 1..100")
        if not isinstance(cfg.fourcc, str) or len(cfg.fourcc) != 4:
            raise ValueError("fourcc must have four characters")
        if not isinstance(cfg.frame_id, str) or not cfg.frame_id.strip():
            raise ValueError("frame_id must be nonempty")
        if not isinstance(cfg.device, str) or not cfg.device:
            raise ValueError("device must be auto or a V4L2 device path")
        return cfg


def resolve_device(device):
    if device != "auto":
        return device
    # video-index0 avoids the metadata node. Refuse ambiguous selection.
    candidates = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
    if not candidates:
        candidates = sorted(glob.glob("/dev/video*"))
    if len(candidates) != 1:
        raise RuntimeError(f"Camera auto selection needs one capture device; found {candidates}. Set device explicitly.")
    return candidates[0]


def capture_width(config):
    return config.width * (2 if config.stereo else 1)


class V4L2Camera:
    def __init__(self, config, capture_factory=None):
        self.config = config
        self._factory = capture_factory or cv2.VideoCapture
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._cap = None
        self._frame = None
        self._error = None
        self._wall_ns = self._monotonic = 0

    def start(self):
        cfg = self.config
        device = resolve_device(cfg.device)
        cap = self._factory(device, cv2.CAP_V4L2)
        self._cap = cap
        try:
            if not cap.isOpened():
                raise RuntimeError(f"Cannot open {device}; check connection, permissions and other users")
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg.fourcc))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, capture_width(cfg))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
            cap.set(cv2.CAP_PROP_FPS, cfg.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # best effort; freshness checked below
            self._thread = threading.Thread(target=self._capture, name="v4l2-camera", daemon=True)
            self._thread.start()
            if not self._ready.wait(cfg.startup_timeout):
                raise RuntimeError("Timed out waiting for first camera frame")
            self.snapshot()
        except BaseException:
            self.close()
            raise

    def _capture(self):
        cfg = self.config
        try:
            while not self._stop.is_set():
                ok, frame = self._cap.read()
                if not ok or frame is None:
                    raise RuntimeError("Camera frame acquisition failed")
                expected = (cfg.height, capture_width(cfg), 3)
                if frame.shape != expected or str(frame.dtype) != "uint8":
                    raise RuntimeError(f"Expected uint8 frame {expected}, got {frame.shape}/{frame.dtype}")
                if cfg.stereo:
                    offset = 0 if cfg.eye == "left" else cfg.width
                    frame = frame[:, offset:offset + cfg.width]
                with self._lock:
                    self._frame = frame.copy()
                    self._wall_ns = time.time_ns()
                    self._monotonic = time.monotonic()
                self._ready.set()
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
            self._ready.set()

    def snapshot(self):
        with self._lock:
            if self._error:
                raise RuntimeError(self._error)
            if self._stop.is_set() or self._frame is None:
                raise RuntimeError("Camera has no frame")
            if time.monotonic() - self._monotonic > self.config.max_frame_age:
                raise RuntimeError("Camera frame is stale")
            return self._frame.copy(), self._wall_ns

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._cap is not None:
            self._cap.release()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        with self._lock:
            self._frame = None
