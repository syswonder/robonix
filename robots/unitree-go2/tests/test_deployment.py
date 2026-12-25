# SPDX-License-Identifier: MulanPSL-2.0
"""Check Go2 manifest resolution without a device or a running ROS graph."""

import os
from pathlib import Path
import subprocess
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
PREFIX = "${ROBONIX_SOURCE_PATH}/"
DEFAULT = ROOT / "robonix_manifest.yaml"
JETSON = ROOT / "deploy/jetson-full-nomotion/robonix_manifest.yaml"
SPORT = ROOT / "deploy/sport-actions/robonix_manifest.yaml"


class DeploymentTest(unittest.TestCase):
    def test_profiles_resolve_the_right_providers(self):
        examples = ROOT / "skills/go2_sport_actions/examples"
        for path in (DEFAULT, JETSON, SPORT, *examples.glob("*seven-skills.yaml")):
            data = yaml.safe_load(path.read_text())
            names = set()
            for kind in ("primitive", "service", "skill"):
                for item in data.get(kind, []):
                    with self.subTest(profile=path.name, provider=item["name"]):
                        self.assertNotIn(item["name"], names)
                        names.add(item["name"])
                        self.assertNotIn("url", item)
                        self.assertTrue(item["path"].startswith(PREFIX))
                        package = (REPO / item["path"].removeprefix(PREFIX)).resolve()
                        self.assertTrue(package.is_relative_to(REPO))
                        if package.is_relative_to(REPO / "robots"):
                            self.assertTrue(package.is_relative_to(ROOT))
                        manifest = package / item.get("manifest", "package_manifest.yaml")
                        if package == REPO / "services/mapping" and not package.exists():
                            self.skipTest("Install the shared mapping package to check its manifests")
                        package_id = yaml.safe_load(manifest.read_text())["package"]["name"]
                        self.assertNotIn("go2w", package_id)
                        if item["name"] == "go2_chassis":
                            self.assertEqual(package_id, "robonix.primitive.unitree.go2.chassis")
            if path in (DEFAULT, JETSON):
                self.assertEqual([p["name"] for p in data["primitive"]],
                                 ["go2_chassis", "go2_sensors", "robot_description", "audio_client_bridge"])
                self.assertIn("mapping", names)
            else:
                self.assertEqual(len(data["skill"]), 7)
                self.assertIn("unitree_go2_sport_runtime", names)
                self.assertNotIn("go2_chassis", names)

    def test_jetson_interface_and_inherited_settings(self):
        interface = yaml.safe_load(JETSON.read_text())["primitive"][0]["config"]["network_interface"]
        output = subprocess.check_output(
            ["bash", "-ec", 'source scripts/env.sh; echo "$GO2_ALLOW_MOTION $CYCLONEDDS_URI"'],
            cwd=ROOT,
            env={"PATH": os.defpath, "GO2_NETWORK_INTERFACE": interface, "GO2_ALLOW_MOTION": "true",
                 "CYCLONEDDS_URI": "stale", "GO2_OPERATOR_PRESENT": "true"},
            text=True, stderr=subprocess.PIPE,
        )
        self.assertTrue(output.startswith("false "))
        self.assertIn(f'NetworkInterface name="{interface}"', output)

    def test_no_motion_defaults(self):
        jetson = yaml.safe_load(JETSON.read_text())
        topic = "/robonix/nomotion/cmd_vel"
        self.assertFalse(jetson["primitive"][0]["config"]["allow_motion"])
        self.assertEqual(jetson["env"]["ROBONIX_VELOCITY_OUTPUT_TOPIC"], topic)
        # A stale velocity output in the calling shell must not arm this deployment.
        result = subprocess.check_output(
            ["bash", "-ec", 'source scripts/env.sh && echo "$GO2_ALLOW_MOTION $ROBONIX_VELOCITY_OUTPUT_TOPIC"'],
            cwd=ROOT,
            env={"PATH": os.defpath, "ROBONIX_VELOCITY_OUTPUT_TOPIC": "/cmd_vel"},
            text=True,
        )
        self.assertEqual(result.strip(), "false " + topic)
