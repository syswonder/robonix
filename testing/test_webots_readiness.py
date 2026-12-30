# SPDX-License-Identifier: MulanPSL-2.0
"""Regression checks against the Webots deployment and its scenario contracts."""

import json
from pathlib import Path
import unittest

import yaml

from testing import webots_readiness as gate
from testing.fake_vlm import server

ROOT = Path(__file__).resolve().parents[1]


class WebotsReadinessTest(unittest.TestCase):
    def test_memory_matches_deployed_provider_and_scenarios(self):
        deploy = ROOT / "robots/pal-tiago/deploy/webots/robonix_manifest.yaml"
        manifest = yaml.safe_load(deploy.read_text())
        provider = next(s for s in manifest["service"] if s["path"].endswith("/services/memory"))
        self.assertIn(provider["name"], gate.REQUIRED_ACTIVE)
        package = yaml.safe_load((ROOT / "services/memory/package_manifest.yaml").read_text())
        contracts = {c["name"] for c in package["capabilities"]}
        self.assertLessEqual(contracts, set(gate.REQUIRED_CAPS))
        for path in (ROOT / "testing/scenarios").rglob("*.yaml"):
            for line in path.read_text().splitlines():
                if line.strip().startswith("contract: robonix/service/memory/"):
                    self.assertIn(line.split()[1], contracts, path)

    def test_skill_must_be_initialized_and_contracts_must_match_exactly(self):
        caps = "\n".join(gate.REQUIRED_CAPS)
        active = "\n".join(f"● {p} [ACTIVE]" for p in gate.REQUIRED_ACTIVE)
        out = f"{caps}\n{active}\n● explore [INACTIVE]"
        self.assertEqual(gate.missing_requirements(out), [])
        self.assertEqual(gate.missing_requirements(out.replace("INACTIVE", "REGISTERED")), ["explore"])
        nav = "robonix/service/navigation/navigate"
        self.assertIn(nav, gate.missing_requirements(out.replace(nav + "\n", "")))

    def test_dualmap_sources_are_prepared_before_image_build(self):
        workflow = yaml.safe_load((ROOT / ".github/workflows/testing.yml").read_text())
        step = next(s["run"] for job in workflow["jobs"].values() for s in job.get("steps", [])
                    if s.get("name", "").startswith("Prepare scene image"))
        prepare = "python3 system/scene/scripts/prepare_dualmap.py --root system/scene/docker/_build/dualmap"
        self.assertLess(step.index(prepare), step.index("docker build"))
        cache = next(s["run"] for job in workflow["jobs"].values() for s in job.get("steps", []) if s.get("id") == "scene_cache")
        self.assertIn("dualmap-inference.patch", cache)
        self.assertIn("requirements/scene-perception-dualmap.txt", cache)

    def test_navigation_refreshes_pose_for_the_same_recent_object(self):
        scenario = yaml.safe_load((ROOT / "testing/scenarios/flow/object_navigation.yaml").read_text())
        messages = []

        def observe(step, output, success=True, error=""):
            expect = scenario["steps"][step]["rtdl"]["children"][0]["expect"]
            leaf = dict(contract_id=expect["contract"], success=success, output=json.dumps(output), error=error)
            messages.append({"role": "user", "content": json.dumps({"leaf_result": leaf})})

        observe(0, {}, False, "hit 8.0s ceiling")
        observe(1, {"objects": [
            {"id": "scene.object.1", "label": "robot", "last_seen_unix": 120},
            {"id": "scene.object.2", "label": "tv", "last_seen_unix": 10},
            {"id": "scene.object.3", "label": "table", "last_seen_unix": 115},
        ]})
        pose = dict(reachable=True, x=1, y=2, yaw=0, reason="approach pose for table")
        observe(2, pose)
        self.assertEqual(server.next_step_index_from_history(scenario, messages), 3)
        observe(3, {"state": "ABORTED"}, False)
        self.assertEqual(server.next_step_index_from_history(scenario, messages), 2)
        self.assertNotIn("nav_x", server.capture_vars_from_history(scenario, messages, 3))
        observe(2, dict(pose, x=4))
        captured = server.capture_vars_from_history(scenario, messages, 3)
        self.assertEqual((captured["object_id"], captured["nav_x"]), ("scene.object.3", 4))
        self.assertEqual(server.next_step_index_from_history(scenario, messages), 3)
        observe(3, {"state": "SUCCEEDED"})
        self.assertEqual(server.next_step_index_from_history(scenario, messages), 4)
