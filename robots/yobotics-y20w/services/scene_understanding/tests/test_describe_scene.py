"""Test the request gate without a camera, ROS or a network connection."""

from pathlib import Path
import os
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


class SceneTests(unittest.TestCase):
    def setUp(self):
        provider = Mock()
        provider.mcp.return_value = lambda fn: fn
        for hook in ("on_init", "on_activate", "on_deactivate", "on_shutdown"):
            getattr(provider, hook).side_effect = lambda fn: fn
        modules = {
            "robonix_api": SimpleNamespace(Service=Mock(return_value=provider), ATLAS=Mock(),
                                           Ok=Mock(), Deferred=Mock()),
            "robonix_api.atlas_types": SimpleNamespace(Transport=Mock()),
            "scene_understanding_mcp": SimpleNamespace(DescribeScene_Request=SimpleNamespace,
                                                        DescribeScene_Response=SimpleNamespace),
            "cv2": Mock(),
            "cv_bridge": Mock(),
            "sensor_msgs.msg": Mock(),
            "requests": Mock(),
        }
        package = str(Path(__file__).resolve().parents[1])
        with patch.dict(sys.modules, modules), patch.object(sys, "path", [package, *sys.path]):
            from scene_understanding import main
        self.scene = main
        self.frame = Mock(return_value=object())
        self.encode = Mock(return_value="image")
        self.model = Mock(return_value="description")

    def describe(self, enabled):
        with patch.multiple(self.scene, get_latest_frame=self.frame,
                            encode_frame_as_data_url=self.encode, call_qwen_vl=self.model):
            return self.scene.describe_scene(SimpleNamespace(enable=enabled))

    def test_disabled_request_never_reads_or_sends_an_image(self):
        result = self.describe(False)
        self.assertFalse(result.enabled)
        self.frame.assert_not_called()
        self.encode.assert_not_called()
        self.model.assert_not_called()

    def test_enabled_request_analyzes_one_frame(self):
        result = self.describe(True)
        self.assertTrue(result.success and result.enabled)
        self.assertEqual(result.detail, "description")
        self.frame.assert_called_once()
        self.model.assert_called_once_with("image")

    def test_model_request_rejects_insecure_urls_and_redirects(self):
        with patch.dict(os.environ, {"DASHSCOPE_API_KEY": "test"}), \
             patch.dict(self.scene.state, upstream="http://example.invalid"):
            self.scene.requests.post.reset_mock()
            with self.assertRaises(ValueError):
                self.scene.call_qwen_vl("image")
            self.scene.requests.post.assert_not_called()
            self.scene.state["upstream"] = "https://example.invalid"
            self.scene.requests.post.return_value.status_code = 307
            with self.assertRaises(RuntimeError):
                self.scene.call_qwen_vl("image")
            self.assertFalse(self.scene.requests.post.call_args.kwargs["allow_redirects"])
