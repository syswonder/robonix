"""Camera backends: real V4L2 (through OpenCV) and a fake test-pattern source.

A backend has three calls: ``open()``, ``read() -> Frame`` and ``close()``.
``open`` and ``read`` raise ``CameraUnavailable`` with a human-readable
reason; the manager logs it and retries later. Backends hold no policy
(when to open, when to close) - that lives in ``manager.py``.

Why OpenCV instead of raw V4L2 ioctls: MJPG frames need a JPEG decoder and
YUYV frames need a colour conversion. ``opencv-python-headless`` ships both,
plus buffer management, as prebuilt wheels for x86_64 and aarch64 (Jetson).
A hand-written ioctl path would still need a JPEG library and several
hundred more lines for mmap buffer handling.
"""

from __future__ import annotations

import os
import time
from typing import Any

from .config import CameraConfig
from .frames import BYTES_PER_PIXEL, Frame

# Pixel formats in preference order: MJPG keeps USB 2.0 bandwidth low at
# 640x480 and above; YUYV is the uncompressed format every UVC camera offers.
PREFERRED_FORMATS = ("MJPG", "YUYV")


class CameraUnavailable(RuntimeError):
    """The device is missing, busy, unreadable or produced no frame."""


def fourcc_to_str(code: float) -> str:
    value = int(code)
    return "".join(chr((value >> (8 * i)) & 0xFF) for i in range(4))


class V4L2Backend:
    """A UVC camera opened through OpenCV's V4L2 capture backend."""

    def __init__(self, cfg: CameraConfig, cv2_module: Any = None) -> None:
        self._cfg = cfg
        self._cv2 = cv2_module
        self._cap: Any = None
        self.pixel_format = ""

    def _cv(self) -> Any:
        if self._cv2 is None:
            try:
                import cv2  # type: ignore[import-not-found]
            except ImportError as exc:
                raise CameraUnavailable(
                    f"OpenCV is not installed ({exc}); run scripts/build.sh"
                ) from exc
            self._cv2 = cv2
        return self._cv2

    def open(self) -> None:
        path = self._cfg.device
        if not os.path.exists(path):
            raise CameraUnavailable(f"device {path} not found (unplugged?)")
        real = os.path.realpath(path)
        if not os.access(real, os.R_OK | os.W_OK):
            raise CameraUnavailable(
                f"no read/write permission on {real} (add the user to group 'video')"
            )
        cv2 = self._cv()
        cap = cv2.VideoCapture(real, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            raise CameraUnavailable(
                f"cannot open {real}: busy (used by another process) "
                "or not a video capture device"
            )
        for fmt in PREFERRED_FORMATS:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt))
            if fourcc_to_str(cap.get(cv2.CAP_PROP_FOURCC)) == fmt:
                self.pixel_format = fmt
                break
        else:
            got = fourcc_to_str(cap.get(cv2.CAP_PROP_FOURCC))
            cap.release()
            raise CameraUnavailable(
                f"{real} offers neither {' nor '.join(PREFERRED_FORMATS)} (reports {got!r})"
            )
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._cfg.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._cfg.height)
        cap.set(cv2.CAP_PROP_FPS, self._cfg.fps)
        self._cap = cap
        try:
            for _ in range(self._cfg.warmup_frames):
                self.read()
        except CameraUnavailable:
            self.close()
            raise

    def read(self) -> Frame:
        if self._cap is None:
            raise CameraUnavailable("device is not open")
        ok, bgr = self._cap.read()
        if not ok or bgr is None:
            raise CameraUnavailable(
                f"read from {self._cfg.device} failed (unplugged or stalled)"
            )
        cv2 = self._cv()
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        height, width = rgb.shape[:2]
        return Frame(width, height, rgb.tobytes(), time.time())

    def close(self) -> None:
        cap, self._cap = self._cap, None
        if cap is not None:
            cap.release()


class FakeBackend:
    """Scrolling colour bars at the configured size; no hardware involved.

    ``present`` and ``busy`` simulate unplugging and another process holding
    the device, so tests and the VM can exercise the failure paths.
    """

    BARS = (
        (255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0),
        (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0),
    )

    def __init__(self, cfg: CameraConfig) -> None:
        self._cfg = cfg
        self.present = True
        self.busy = False
        self.is_open = False
        self.open_count = 0
        self.close_count = 0
        self._frame_no = 0
        width = cfg.width
        row = bytearray()
        for x in range(width):
            row += bytes(self.BARS[x * len(self.BARS) // width])
        self._row = bytes(row)

    def open(self) -> None:
        if not self.present:
            raise CameraUnavailable(f"device {self._cfg.device} not found (unplugged?)")
        if self.busy:
            raise CameraUnavailable(
                f"cannot open {self._cfg.device}: busy (used by another process)"
            )
        self.is_open = True
        self.open_count += 1

    def read(self) -> Frame:
        if not self.is_open:
            raise CameraUnavailable("device is not open")
        if not self.present:
            raise CameraUnavailable(
                f"read from {self._cfg.device} failed (unplugged or stalled)"
            )
        shift = (self._frame_no * 4 % self._cfg.width) * BYTES_PER_PIXEL
        self._frame_no += 1
        row = self._row[shift:] + self._row[:shift]
        return Frame(self._cfg.width, self._cfg.height, row * self._cfg.height, time.time())

    def close(self) -> None:
        if self.is_open:
            self.close_count += 1
        self.is_open = False


def make_backend(cfg: CameraConfig) -> V4L2Backend | FakeBackend:
    return FakeBackend(cfg) if cfg.backend == "fake" else V4L2Backend(cfg)
