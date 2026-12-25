#!/usr/bin/env python3
"""Keep deployment-target manifests on the same public capability surface."""

from pathlib import Path
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]
MANIFESTS = (
    "package_manifest.yaml",
    "package_manifest.jetson-native.yaml",
    "package_manifest.jetson-docker.yaml",
)


def capabilities(manifest: str) -> list[dict]:
    return yaml.safe_load((ROOT / manifest).read_text())["capabilities"]


class PackageManifestTests(unittest.TestCase):
    def test_candidate_contract_is_local_and_referenced_by_every_target(self) -> None:
        contract = ROOT / "capabilities/get_pose_candidates.v1.toml"
        idl = ROOT / "capabilities/lib/map/srv/GetPoseCandidates.srv"
        self.assertTrue(contract.is_file())
        self.assertTrue(idl.is_file())
        self.assertIn("map/srv/GetPoseCandidates.srv", contract.read_text())
        for manifest in MANIFESTS:
            with self.subTest(manifest=manifest):
                candidates = [
                    entry for entry in capabilities(manifest)
                    if entry["name"] == "robonix/service/map/get_pose_candidates"
                ]
                self.assertEqual(len(candidates), 1)
                self.assertEqual(ROOT / candidates[0]["path"], contract)
                self.assertEqual(set(candidates[0]["transport"]), {"mcp", "grpc"})

    def test_all_targets_declare_the_same_capabilities(self) -> None:
        expected = capabilities(MANIFESTS[0])
        self.assertTrue(expected)
        names = [entry["name"] for entry in expected]
        self.assertNotIn("robonix/service/map/driver", names)
        self.assertNotIn("robonix/lifecycle/driver", names)
        for manifest in MANIFESTS[1:]:
            with self.subTest(manifest=manifest):
                self.assertEqual(expected, capabilities(manifest))


if __name__ == "__main__":
    unittest.main()
