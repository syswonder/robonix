# SPDX-License-Identifier: Apache-2.0
"""Local package-catalog checks on package_manifest.yaml and config.spec.

Stdlib only (no YAML parser): the manifest is flat enough to check by line.
"""
from __future__ import annotations

import re
import unittest
from pathlib import Path

from jetson_health.config import DEFAULTS

ROOT = Path(__file__).resolve().parent.parent
MANIFEST = (ROOT / "package_manifest.yaml").read_text(encoding="utf-8")
SPEC = (ROOT / "config.spec").read_text(encoding="utf-8")


def value(key: str) -> str | None:
    match = re.search(rf"^\s*{key}:\s*(.+?)\s*$", MANIFEST, re.MULTILINE)
    return match.group(1) if match else None


class ManifestTest(unittest.TestCase):
    def test_required_fields(self):
        for key in ("manifestVersion", "name", "version", "description", "license", "start"):
            self.assertTrue(value(key), key)
        self.assertEqual(value("name"), "robonix.primitive.nvidia.jetson.health")
        self.assertEqual(value("license"), "Apache-2.0")
        self.assertRegex(value("version"), r"^\d+\.\d+\.\d+$")

    def test_maintainer_format(self):
        maintainers = re.findall(r"^\s*-\s*(.+<[^<>@\s]+@[^<>\s]+>)\s*$", MANIFEST, re.MULTILINE)
        self.assertEqual(len(maintainers), 1)

    def test_declares_only_standard_health_contracts(self):
        contracts = re.findall(r"^\s*-\s*name:\s*(\S+)\s*$", MANIFEST, re.MULTILINE)
        self.assertEqual(contracts, ["robonix/primitive/health/state", "robonix/primitive/health/stream"])
        self.assertNotIn("driver", MANIFEST.split("capabilities:")[1])

    def test_scripts_exist(self):
        for script in ("scripts/build.sh", "scripts/start.sh"):
            self.assertTrue((ROOT / script).is_file(), script)

    def test_config_spec_documents_every_key(self):
        documented = set(re.findall(r"^  (\w+):", SPEC, re.MULTILINE))
        self.assertEqual(documented, set(DEFAULTS))


if __name__ == "__main__":
    unittest.main()
