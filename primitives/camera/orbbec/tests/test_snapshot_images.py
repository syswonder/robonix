# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the snapshot JPEG conversion (no ROS graph needed)."""

from __future__ import annotations

import io
import unittest
from types import SimpleNamespace

import numpy as np
from PIL import Image

from orbbec_camera.images import calibrated_rgb, to_jpeg


def image_msg(array: np.ndarray, encoding: str, step: int | None = None):
    """Build the attribute surface to_jpeg consumes from a NumPy array."""
    height, width = array.shape[:2]
    raw = array.tobytes()
    return SimpleNamespace(
        height=height,
        width=width,
        encoding=encoding,
        step=step if step is not None else len(raw) // height,
        data=raw,
    )


def decode(jpeg: bytes) -> Image.Image:
    return Image.open(io.BytesIO(jpeg))


class ToJpegTest(unittest.TestCase):
    def test_rgb8_roundtrip_keeps_colour(self):
        arr = np.zeros((2, 4, 3), np.uint8)
        arr[:, :2] = (255, 0, 0)
        arr[:, 2:] = (0, 0, 255)
        jpeg, width, height = to_jpeg(image_msg(arr, "rgb8"), max_width=0)
        self.assertEqual((width, height), (4, 2))
        im = decode(jpeg)
        self.assertEqual(im.size, (4, 2))
        self.assertGreater(im.getpixel((0, 0))[0], 200)
        self.assertLess(im.getpixel((0, 0))[1], 60)
        self.assertGreater(im.getpixel((3, 0))[2], 200)

    def test_bgr8_is_swapped_to_rgb(self):
        arr = np.zeros((8, 8, 3), np.uint8)
        arr[:, :] = (0, 0, 255)  # Red in BGR order
        jpeg, _, _ = to_jpeg(image_msg(arr, "bgr8"), max_width=0)
        r, _g, b = decode(jpeg).getpixel((4, 4))
        self.assertGreater(r, 200)
        self.assertLess(b, 60)

    def test_depth_16uc1_normalised_over_max_range(self):
        depth = np.array([[0, 1500, 3000, 6000]], np.uint16)
        jpeg, width, _ = to_jpeg(
            image_msg(depth, "16uc1"), max_width=0, max_depth_m=3.0
        )
        im = decode(jpeg)
        self.assertEqual(width, 4)
        self.assertEqual(im.mode, "L")
        near, mid, far, clipped = (im.getpixel((x, 0)) for x in range(4))
        self.assertLess(near, 10)
        self.assertAlmostEqual(mid, 127, delta=6)
        self.assertGreater(far, 240)
        self.assertGreater(clipped, 240)  # beyond range clips to white

    def test_downscale_preserves_aspect(self):
        arr = np.zeros((2, 4, 3), np.uint8)
        jpeg, width, height = to_jpeg(image_msg(arr, "rgb8"), max_width=2)
        self.assertEqual((width, height), (2, 1))
        self.assertEqual(decode(jpeg).size, (2, 1))

    def test_row_padding_is_sliced_off(self):
        arr = np.zeros((2, 4, 3), np.uint8)
        arr[:, :2] = (255, 0, 0)
        arr[:, 2:] = (0, 0, 255)
        padded = np.zeros((2, 16), np.uint8)
        padded[:, :12] = arr.reshape(2, 12)
        msg = SimpleNamespace(
            height=2, width=4, encoding="rgb8", step=16, data=padded.tobytes()
        )
        jpeg, _, _ = to_jpeg(msg, max_width=0)
        im = decode(jpeg)
        self.assertGreater(im.getpixel((0, 0))[0], 200)
        self.assertGreater(im.getpixel((3, 0))[2], 200)

    def test_mjpeg_passes_through_when_not_resized(self):
        src = Image.new("RGB", (8, 4), (10, 200, 30))
        buf = io.BytesIO()
        src.save(buf, format="JPEG", quality=90)
        jpeg, width, height = to_jpeg(
            SimpleNamespace(
                height=4, width=8, encoding="mjpeg", step=0, data=buf.getvalue()
            ),
            max_width=0,
        )
        self.assertEqual((width, height), (8, 4))
        self.assertEqual(jpeg, buf.getvalue())

    def test_unsupported_encoding_raises(self):
        with self.assertRaises(ValueError):
            to_jpeg(
                SimpleNamespace(
                    height=1, width=1, encoding="yuv422", step=2, data=b"\x00\x00"
                )
            )

    def test_calibrated_rgb_preserves_color(self):
        try:
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("OpenCV not installed")
        arr = np.zeros((8, 8, 3), np.uint8)
        arr[:, :] = (10, 200, 30)  # RGB green
        msg = image_msg(arr, "rgb8")
        rgb, width, height = calibrated_rgb(
            msg,
            k=[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            d=[0.0, 0.0, 0.0, 0.0, 0.0],
        )
        self.assertEqual((width, height), (8, 8))
        self.assertEqual(rgb, arr.tobytes())

    def test_calibrated_rgb_decodes_mjpeg(self):
        try:
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("OpenCV not installed")
        src = Image.new("RGB", (8, 8), (10, 200, 30))
        buf = io.BytesIO()
        src.save(buf, format="JPEG", quality=100)
        msg = SimpleNamespace(
            height=8, width=8, encoding="mjpeg", step=0, data=buf.getvalue()
        )
        rgb, width, height = calibrated_rgb(
            msg,
            k=[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            d=[0.0, 0.0, 0.0, 0.0, 0.0],
        )
        self.assertEqual((width, height), (8, 8))
        pixels = np.frombuffer(rgb, np.uint8).reshape(height, width, 3)
        np.testing.assert_allclose(pixels[4, 4], [10, 200, 30], atol=3)


if __name__ == "__main__":
    unittest.main()
