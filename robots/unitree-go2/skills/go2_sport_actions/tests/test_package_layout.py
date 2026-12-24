# SPDX-License-Identifier: Apache-2.0
"""Public provider boundaries and the shared service's wire compatibility."""
from pathlib import Path
import unittest

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib

import yaml

from go2_sport_actions.skills import DEFINITIONS

ROOT = Path(__file__).resolve().parents[1]


class PackageLayoutTests(unittest.TestCase):
    def assert_contract(self, root, cap):
        with (root / cap["path"]).open("rb") as stream:
            contract = tomllib.load(stream)["contract"]
        self.assertEqual(contract["id"], cap["name"])

    def test_skill_package_publishes_only_seven_namespaces(self):
        manifest = yaml.safe_load((ROOT / "package_manifest.yaml").read_text())
        caps = manifest["capabilities"]
        public = {c["name"] for c in caps}
        self.assertEqual(len(public), 21)
        combined = set()
        for action in DEFINITIONS:
            path = ROOT / f'package_manifest.{action["action"]}.yaml'
            spec = yaml.safe_load(path.read_text())
            names = {c["name"] for c in spec["capabilities"]}
            self.assertEqual(names, {
                f'{action["namespace"]}/{op}' for op in ("execute", "status", "cancel")
            })
            for cap in spec["capabilities"]:
                self.assert_contract(ROOT, cap)
            combined.update(names)
        self.assertEqual(public, combined)
        alias = ROOT / "package_manifest.catalog.yaml"
        if alias.exists():
            self.assertEqual(yaml.safe_load(alias.read_text()), manifest)

    def test_service_is_a_separate_package_without_skill_contracts(self):
        root = ROOT.parents[1] / "services/runtime_service"
        manifest = yaml.safe_load((root / "package_manifest.yaml").read_text())
        self.assertEqual(manifest["package"]["name"], "robonix.service.unitree.go2.sport_runtime")
        self.assertEqual(len(manifest["capabilities"]), 3)
        for cap in manifest["capabilities"]:
            self.assertTrue(cap["name"].startswith("robonix/service/unitree_go2_sport_runtime/"))
            self.assert_contract(root, cap)

    def test_client_bindings_use_the_runtime_contracts(self):
        runtime = ROOT.parents[1] / "services/runtime_service/capabilities"
        for name in ("execute", "status", "cancel"):
            client = ROOT / "capabilities/consumed" / f"runtime_{name}.v1.toml"
            self.assertTrue(client.samefile(runtime / f"{name}.v1.toml"))
        for name in ("ExecuteAction", "GetActionStatus", "CancelAction"):
            relative = Path("lib/go2_sport_actions/srv") / (name + ".srv")
            self.assertTrue((ROOT / "capabilities" / relative).samefile(runtime / relative))

    def test_deployments_resolve_the_separate_service(self):
        for name in ("seven-skills.yaml", "offline-seven-skills.yaml"):
            manifest = yaml.safe_load((ROOT / "examples" / name).read_text())
            service = manifest["service"][0]
            self.assertEqual(service["path"], "${ROBONIX_SOURCE_PATH}/robots/unitree-go2/services/runtime_service")
            self.assertNotIn("manifest", service)
            self.assertEqual(len(manifest["skill"]), 7)


if __name__ == "__main__":
    unittest.main()
