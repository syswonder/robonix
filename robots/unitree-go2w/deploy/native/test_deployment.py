# SPDX-License-Identifier: MulanPSL-2.0
"""Check the native Go2-W selection before any provider starts."""

from pathlib import Path
import unittest

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
REPO = ROOT.parents[1]
PREFIX = "${ROBONIX_SOURCE_PATH}/"


class NativeDeploymentTest(unittest.TestCase):
    def test_one_native_manifest(self):
        self.assertTrue((HERE / "robonix_manifest.yaml").samefile(ROOT / "robonix_manifest.yaml"))
        for profile in ("sport-actions", "jetson-full-nomotion"):
            self.assertFalse((ROOT / "deploy" / profile / "robonix_manifest.yaml").exists())

    def test_providers_and_order(self):
        data = yaml.safe_load((ROOT / "robonix_manifest.yaml").read_text())
        providers = data["primitive"] + data["service"] + data["skill"]
        self.assertEqual([p["name"] for p in providers], [
            "go2w_native", "audio_client_bridge", "go2w_chassis_motion", "go2w_visual_action", "speech"
        ])
        self.assertIs(providers[2]["config"]["allow_motion"], False)
        for item in providers:
            with self.subTest(provider=item["name"]):
                self.assertNotIn("url", item)
                self.assertTrue(item["path"].startswith(PREFIX))
                package = (REPO / item["path"][len(PREFIX):]).resolve()
                manifest = package / item.get("manifest", "package_manifest.yaml")
                package_id = yaml.safe_load(manifest.read_text())["package"]["name"]
                if item["name"] == "audio_client_bridge":
                    self.assertEqual(package, REPO / "primitives/audio/client_bridge")
                    self.assertEqual(package_id, "robonix.primitive.audio.client_bridge")
                else:
                    self.assertIn(ROOT, package.parents)
                    self.assertIn(".unitree.go2w", package_id)
