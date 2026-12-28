# SPDX-License-Identifier: Apache-2.0
from __future__ import annotations

from io import BytesIO

import numpy as np
from PIL import Image as PILImage

# Encodings whose `data` is already an encoded still image.
_PASSTHROUGH = frozenset({"mjpeg", "jpeg", "jpg"})

# channels + numpy dtype per raw pixel encoding. Depth encodings are metric
# (16UC1 in millimetres, 32FC1 in metres) and get normalised for display.
_RAW_ENCODINGS = {
    "rgb8": (3, np.uint8),
    "bgr8": (3, np.uint8),
    "rgba8": (4, np.uint8),
    "bgra8": (4, np.uint8),
    "mono8": (1, np.uint8),
    "8uc1": (1, np.uint8),
    "16uc1": (1, np.uint16),
    "mono16": (1, np.uint16),
    "32fc1": (1, np.float32),
}


def to_jpeg(
    msg,
    *,
    max_width: int = 640,
    quality: int = 85,
    max_depth_m: float = 3.0,
) -> tuple[bytes, int, int]:
    width = int(msg.width)
    height = int(msg.height)
    if width <= 0 or height <= 0:
        raise ValueError(f"invalid image size {width}x{height}")
    encoding = str(msg.encoding or "").lower()

    if encoding in _PASSTHROUGH and (max_width <= 0 or width <= max_width):
        return bytes(msg.data), width, height

    if encoding in _PASSTHROUGH:
        image = PILImage.open(BytesIO(bytes(msg.data)))
        image.load()
        image = image.convert("RGB")
    else:
        image = PILImage.fromarray(_pixels(msg, encoding, width, height, max_depth_m))

    if max_width > 0 and image.width > max_width:
        target_h = max(1, round(image.height * max_width / image.width))
        image = image.resize((max_width, target_h), PILImage.LANCZOS)

    buf = BytesIO()
    image.save(buf, format="JPEG", quality=int(quality))
    return buf.getvalue(), image.width, image.height


def calibrated_rgb(
    msg,
    *,
    k,
    d,
) -> tuple[bytes, int, int]:
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError(
            "OpenCV (cv2) is required for calibrated camera images"
        ) from exc

    width = int(msg.width)
    height = int(msg.height)
    if width <= 0 or height <= 0:
        raise ValueError(f"invalid image size {width}x{height}")
    encoding = str(msg.encoding or "").lower()

    if encoding in _PASSTHROUGH:
        bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError("could not decode the camera frame")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    else:
        rgb = _pixels(msg, encoding, width, height, 3.0)

    camera_matrix = np.asarray(k, dtype=np.float64).reshape(3, 3)
    dist_coeffs = np.asarray(d, dtype=np.float64).reshape(-1)
    if rgb.shape != (height, width, 3):
        raise ValueError("expected a color frame at sensor resolution")
    image = cv2.undistort(rgb, camera_matrix, dist_coeffs, None, camera_matrix)
    return image.tobytes(), width, height


def _raw(msg, encoding, width, height):
    spec = _RAW_ENCODINGS.get(encoding)
    if spec is None:
        raise ValueError(f"unsupported image encoding: {encoding!r}")
    channels, dtype = spec

    row_bytes = width * channels * np.dtype(dtype).itemsize
    # `step` may exceed the pixel bytes per row (row padding) — slice it off
    # instead of assuming the buffer is tightly packed.
    step = int(getattr(msg, "step", 0) or row_bytes)
    if step < row_bytes:
        raise ValueError(f"step {step} < row size {row_bytes}")
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8, count=step * height)
    rows = raw.reshape(height, step)[:, :row_bytes]
    dtype = np.dtype(dtype).newbyteorder(
        ">" if getattr(msg, "is_bigendian", False) else "<"
    )
    pixels = rows.view(dtype)
    return (
        pixels.reshape(height, width)
        if channels == 1
        else pixels.reshape(height, width, channels)
    )


def _pixels(
    msg, encoding: str, width: int, height: int, max_depth_m: float
) -> np.ndarray:
    arr = _raw(msg, encoding, width, height)
    if encoding == "rgb8":
        return arr
    if encoding == "bgr8":
        return arr[:, :, ::-1]
    if encoding == "rgba8":
        return arr[:, :, :3]
    if encoding == "bgra8":
        return arr[:, :, [2, 1, 0]]
    if encoding in ("mono8", "8uc1"):
        return arr
    if encoding in ("16uc1", "mono16"):
        metres = arr.astype(np.float32) / 1000.0
    else:  # 32fc1
        metres = arr.astype(np.float32)
    grey = np.clip(metres / max(max_depth_m, 1e-6) * 255.0, 0.0, 255.0)
    grey = np.nan_to_num(grey, nan=0.0, posinf=255.0, neginf=0.0)
    return grey.astype(np.uint8)


def rectified_depth(msg, k, d):
    import cv2

    if msg.encoding != "16UC1" or msg.step < msg.width * 2:
        raise ValueError("expected 16UC1 millimetres")
    raw = _raw(msg, "16uc1", msg.width, msg.height)
    matrix = np.asarray(k, dtype=float).reshape(3, 3)
    maps = cv2.initUndistortRectifyMap(
        matrix,
        np.asarray(d, dtype=float),
        None,
        matrix,
        (msg.width, msg.height),
        cv2.CV_32FC1,
    )
    # Nearest neighbour keeps depth discontinuities intact.
    metres = cv2.remap(raw.astype(np.float32), *maps, cv2.INTER_NEAREST) / 1000
    return metres.astype("<f4").tobytes()
