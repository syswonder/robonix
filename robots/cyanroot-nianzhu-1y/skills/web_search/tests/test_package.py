"""Package metadata: manifest fields, the one contract, its IDL, README config table."""
from __future__ import annotations

import re
import sys
from pathlib import Path

import yaml

if sys.version_info >= (3, 11):
    import tomllib
else:  # pragma: no cover
    import tomli as tomllib

from web_search_skill import provider
from web_search_skill.config import KNOBS

ROOT = Path(__file__).resolve().parents[1]
CAPS = ROOT / "capabilities"


def manifest() -> dict:
    return yaml.safe_load((ROOT / "package_manifest.yaml").read_text())


def contracts() -> dict:
    found = {}
    for path in CAPS.rglob("*.toml"):
        if "lib" in path.relative_to(CAPS).parts:
            continue
        data = tomllib.loads(path.read_text())
        found[data["contract"]["id"]] = data
    return found


def test_manifest_required_fields():
    m = manifest()
    assert m["manifestVersion"] == 1
    pkg = m["package"]
    assert pkg["name"] == "robonix.skill.web_search"
    assert re.fullmatch(r"\d+\.\d+\.\d+", pkg["version"])
    assert pkg["description"].strip()
    assert pkg["license"] == "Apache-2.0"
    for who in pkg["maintainers"]:
        assert re.fullmatch(r"[^<>]+ <[^<>@\s]+@[^<>@\s]+>", who), who
    assert m["start"] and m["build"]
    assert m["depends"] == []


def test_manifest_declares_only_the_package_contract_and_no_driver():
    names = [c["name"] for c in manifest()["capabilities"]]
    assert names == [provider.CONTRACT]
    assert not any(n.endswith("/driver") for n in names)


def test_contract_defined_in_package_with_idl():
    found = contracts()
    assert set(found) == {provider.CONTRACT}
    c = found[provider.CONTRACT]
    assert c["contract"]["version"] == "1"
    assert c["mode"]["type"] == "rpc"
    idl = CAPS / "lib" / c["contract"]["idl"]
    assert idl.is_file()
    fields = [line.split("#")[0].strip() for line in idl.read_text().splitlines()]
    fields = [f for f in fields if f]
    assert fields == ["string query", "---", "bool success", "string text"]


def test_contract_inside_provider_namespace():
    assert provider.CONTRACT.startswith(provider.NAMESPACE + "/")


def test_start_script_runs_the_provider_module():
    start = (ROOT / "scripts" / "start.sh").read_text()
    assert "-m web_search_skill.provider" in start
    # rbnx owns the instance's process group; a global pkill could stop
    # another deployment running the same module.
    assert "stop" not in manifest()


def test_readme_documents_every_config_key_with_its_default():
    readme = (ROOT / "README.md").read_text()
    for key, knob in KNOBS.items():
        default = str(knob.default).lower() if isinstance(knob.default, bool) else str(knob.default)
        row = re.search(rf"^\|\s*`{key}`\s*\|[^\n]*$", readme, re.MULTILINE)
        assert row, key
        assert f"`{default}`" in row.group(0), (key, default)
