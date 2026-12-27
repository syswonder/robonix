import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

sdk = ModuleType("pyorbbecsdk")
sdk.OBFormat = SimpleNamespace(**{name: name for name in ("RGB", "BGR", "MJPG", "YUYV", "UYVY", "I420", "NV12", "NV21")})
spec = importlib.util.spec_from_file_location("camera_utils", Path(__file__).resolve().parents[1] / "src/camera_utils.py")
camera_utils = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"pyorbbecsdk": sdk}):
    spec.loader.exec_module(camera_utils)


def frame(kind, data, width=2, height=2):
    return SimpleNamespace(get_width=lambda: width, get_height=lambda: height, get_format=lambda: kind, get_data=lambda: data)


class ColorFrameTests(unittest.TestCase):
    def test_bgr_preserves_channel_order(self):
        pixels = np.array([[[3, 8, 120]] * 2] * 2, dtype=np.uint8)
        result = camera_utils.frame_to_bgr_image(frame("BGR", pixels.tobytes()))
        np.testing.assert_array_equal(result, pixels)

    def test_rgb_swaps_red_and_blue(self):
        pixels = np.array([[[120, 8, 3]] * 2] * 2, dtype=np.uint8)
        result = camera_utils.frame_to_bgr_image(frame("RGB", pixels.tobytes()))
        np.testing.assert_array_equal(result, pixels[:, :, ::-1])

    def test_i420_buffer_matches_opencv(self):
        pixels = np.full((2, 2, 3), 80, dtype=np.uint8)
        encoded = cv2.cvtColor(pixels, cv2.COLOR_BGR2YUV_I420)
        expected = cv2.cvtColor(encoded, cv2.COLOR_YUV2BGR_I420)
        result = camera_utils.frame_to_bgr_image(frame("I420", encoded.tobytes()))
        np.testing.assert_array_equal(result, expected)

    def test_rejects_truncated_rgb_buffer(self):
        with self.assertRaises(ValueError):
            camera_utils.frame_to_bgr_image(frame("RGB", b"short"))


if __name__ == "__main__":
    unittest.main()
