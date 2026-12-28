"""Tests for tools/catalog_check.py on synthetic packages."""

import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import catalog_check  # noqa: E402

NAME = "robonix.primitive.example.chassis"


@pytest.fixture
def caps_dir(tmp_path):
    root = tmp_path / "capabilities"
    for cid in ("robonix/primitive/chassis/move", "robonix/primitive/chassis/driver"):
        path = root / (cid.split("/", 1)[1] + ".v1.toml")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f'[contract]\nid = "{cid}"\nversion = "1"\n')
    return root


def make_repo(tmp_path, **changes):
    repo = tmp_path / "repo"
    (repo / "tools").mkdir(parents=True)
    package = {"name": NAME, "version": "0.1.0", "description": "d", "license": "Apache-2.0",
               "tags": ["chassis"], "maintainers": ["Some Maintainer <m@example.invalid>"]}
    manifest = {"manifestVersion": 1, "package": package, "start": "true",
                "capabilities": [{"name": "robonix/primitive/chassis/move"}], "depends": []}
    for key, value in changes.items():
        (package if key in package else manifest)[key] = value
    (repo / "package_manifest.yaml").write_text(yaml.safe_dump(manifest))
    (repo / "tools" / "catalog_entry.yaml").write_text(f"name: {NAME}\n")
    return repo


def failed(repo, caps_dir):
    results = catalog_check.run_checks(repo, caps_dir, repo / "tools" / "catalog_entry.yaml")
    return [number for number, _, ok, _ in results if not ok]


def test_valid_package_passes(tmp_path, caps_dir):
    repo = make_repo(tmp_path)
    assert failed(repo, caps_dir) == []
    assert catalog_check.main(["--repo", str(repo), "--capabilities-dir", str(caps_dir)]) == 0


@pytest.mark.parametrize(
    "changes, check",
    [
        ({"name": "robonix.primitive.other"}, "2"),
        ({"tags": []}, "3"),
        ({"maintainers": ["no email here"]}, "4"),
        ({"capabilities": [{"name": "robonix/primitive/chassis/fly"}]}, "5"),
        ({"depends": [{"name": "x", "path": "../outside"}]}, "6"),
        ({"capabilities": [{"name": "robonix/primitive/chassis/driver"}]}, "S"),
        ({"capabilities": [{"name": "robonix/primitive/chassis/move"}] * 2}, "S"),
    ],
)
def test_each_check_fails_on_its_defect(tmp_path, caps_dir, changes, check):
    assert check in failed(make_repo(tmp_path, **changes), caps_dir)


def test_missing_manifest_fails_check_1(tmp_path, caps_dir):
    repo = make_repo(tmp_path)
    (repo / "package_manifest.yaml").unlink()
    assert failed(repo, caps_dir) == ["1"]
    assert catalog_check.main(["--repo", str(repo), "--capabilities-dir", str(caps_dir)]) == 1


def test_missing_capabilities_dir_is_usage_error(tmp_path):
    repo = make_repo(tmp_path)
    assert catalog_check.main(["--repo", str(repo), "--capabilities-dir",
                               str(tmp_path / "absent")]) == 2
