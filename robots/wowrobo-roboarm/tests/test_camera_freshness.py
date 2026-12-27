import importlib.util
from pathlib import Path
import sys
import time
from types import ModuleType
import unittest
from unittest.mock import patch

import numpy as np


def module(name, **attributes):
    result = ModuleType(name)
    result.__dict__.update(attributes)
    return result


class SkillStub:
    def __init__(self, **kwargs):
        pass

    def on_init(self, callback):
        return callback

    on_activate = on_init
    on_deactivate = on_init


noop = lambda *args, **kwargs: None
stubs = {
    "cv2": module("cv2"),
    "robonix_api": module("robonix_api", ATLAS=None, Err=noop, Ok=noop, Skill=SkillStub),
    "roboarm_core.arm.robonix_arm": module("robonix_arm", RobonixArm=object),
    "roboarm_core.config": module("config", init_config=noop),
    "roboarm_core.llm.catch_by_llm": module("catch_by_llm", grasp_all_by_instruction=noop, grasp_by_instruction=noop, place_by_instruction=noop),
    "roboarm_core.cv2_display": module("cv2_display", destroy_all_windows=noop),
    "roboarm_core.vision.detect_viz": module("detect_viz", is_dev_mode=lambda: False),
    "sensor_msgs.msg": module("sensor_msgs.msg", Image=object),
}
spec = importlib.util.spec_from_file_location("grasp_main_test", Path(__file__).resolve().parents[1] / "skills/roboarm_grasp/roboarm_grasp/main.py")
grasp = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, stubs):
    spec.loader.exec_module(grasp)


class CameraFreshnessTests(unittest.TestCase):
    def setUp(self):
        grasp._latest_bgr = np.ones((2, 2, 3), dtype=np.uint8)
        grasp._latest_bgr_received = time.monotonic()

    def test_returns_a_copy_of_a_fresh_frame(self):
        result = grasp._get_bgr_frame(timeout_s=0.01)
        np.testing.assert_array_equal(result, grasp._latest_bgr)
        self.assertIsNot(result, grasp._latest_bgr)

    def test_rejects_a_stale_frame(self):
        grasp._latest_bgr_received = time.monotonic() - 2
        self.assertIsNone(grasp._get_bgr_frame(timeout_s=0.01))

    def test_rgb_callback_refreshes_receipt_time(self):
        grasp._latest_bgr_received = 0
        with patch.object(grasp, "_ros_rgb_to_bgr", return_value=np.zeros((1, 1, 3))):
            grasp._on_rgb(object())
        self.assertGreater(grasp._latest_bgr_received, 0)
        self.assertEqual(grasp._get_bgr_frame(timeout_s=0.01).shape, (1, 1, 3))


if __name__ == "__main__":
    unittest.main()
