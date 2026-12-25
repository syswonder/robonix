"""PNG loading and binarization (Otsu thresholding).

Pure numpy implementation with no OpenCV dependency. Ink pixels are True (1), background is False (0).
"""

from __future__ import annotations

import numpy as np
from PIL import Image


def load_gray(path: str) -> np.ndarray:
    """Load an image and convert it to a float64 grayscale array with values 0 (black) to 255 (white)."""
    with Image.open(path) as im:
        gray = np.asarray(im.convert("L"), dtype=np.float64)
    if gray.ndim != 2:
        raise ValueError("Image must be single-channel grayscale or a convertible color image: %s" % path)
    return gray


def otsu_threshold(gray: np.ndarray) -> float:
    """Compute the Otsu global threshold for a grayscale image (returns t; ink = pixel < t)."""
    hist, _ = np.histogram(gray, bins=256, range=(0, 256))
    total = gray.size
    if total == 0:
        return 128.0
    sum_total = float(np.dot(np.arange(256), hist))
    sum_bg = 0.0
    weight_bg = 0
    best_thresh = 128.0
    best_var = -1.0
    # Background = gray levels [0, t), foreground = [t, 255]
    for t in range(1, 256):
        weight_bg += hist[t - 1]
        if weight_bg == 0:
            continue
        weight_fg = total - weight_bg
        if weight_fg == 0:
            break
        sum_bg += (t - 1) * hist[t - 1]
        mean_bg = sum_bg / weight_bg
        mean_fg = (sum_total - sum_bg) / weight_fg
        between = weight_bg * weight_fg * (mean_bg - mean_fg) ** 2
        if between > best_var:
            best_var = between
            best_thresh = t
    return best_thresh


def binarize(
    gray: np.ndarray,
    threshold: float | None = None,
    invert: bool = False,
) -> np.ndarray:
    """Binarize and return a bool array; True = ink to be drawn.

    Parameters
    ----------
    threshold:
        Pixel threshold (0-255). When None, computed automatically with Otsu.
    invert:
        False — darker pixels are treated as ink; True — brighter pixels are treated as ink.
    """
    if threshold is None:
        threshold = otsu_threshold(gray)
    ink = gray < threshold if not invert else gray >= threshold
    return ink.astype(bool)


def load_binary(path: str, threshold: float | None = None, invert: bool = False) -> np.ndarray:
    """Load a PNG and binarize it, returning a bool array."""
    return binarize(load_gray(path), threshold=threshold, invert=invert)
