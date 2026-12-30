# SPDX-License-Identifier: MulanPSL-2.0
"""Regression checks against the Webots deployment and its scenario contracts."""

from pathlib import Path
import unittest

import yaml

from testing import webots_readiness as gate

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
