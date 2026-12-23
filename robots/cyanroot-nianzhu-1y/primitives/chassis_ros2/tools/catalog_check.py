#!/usr/bin/env python3
"""Local version of the six automatic checks of the Robonix package catalog.

  1 manifest      package_manifest.yaml at the repository root, tracked by git
  2 name          package.name well-formed and matching the repository name
  3 fields        manifestVersion, name, version, description, license, start
  4 maintainers   every entry written as "Name <email>"
  5 contracts     every capability is a defined Robonix contract; no lifecycle
                  Driver and no package-local contract definitions
  6 depends       every dependency names a package and exactly one source

Whether the repository is public is not checked here.
Usage: python3 tools/catalog_check.py [--repo PATH] [--capabilities-dir DIR]
Exit code 0 = all six pass, 1 = a check failed, 2 = setup error.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
MANIFEST = "package_manifest.yaml"
NAME_RE = re.compile(r"^robonix\.(primitive|service|skill)(\.[a-z0-9_]+){2,}$")
VERSION_RE = re.compile(r"^\d+\.\d+\.\d+([-+][0-9A-Za-z.-]+)?$")
MAINTAINER_RE = re.compile(r"^[^<>@]+ <[^<>@\s]+@[^<>@\s]+\.[^<>@\s]+>$")


def known_contracts(capabilities_dir: Path | None) -> set[str]:
    if capabilities_dir is None:
        lines = (HERE / "robonix_contracts.txt").read_text().splitlines()
        return {line.split()[0] for line in lines if line and not line.startswith("#")}
    ids = set()
    for toml in capabilities_dir.rglob("*.toml"):
        match = re.search(r'^id\s*=\s*"([^"]+)"', toml.read_text(), re.M)
        if match:
            ids.add(match.group(1))
    return ids


def expected_repo_name(package_name: str) -> str:
    """robonix.primitive.vendor.model.chassis -> primitive-vendor-model-chassis-rbnx"""
    parts = package_name.split(".")[1:]
    return "-".join(p.replace("_", "-") for p in parts) + "-rbnx"


def run_checks(repo: Path, contracts: set[str]) -> list[tuple[str, bool, str]]:
    results = []
    path = repo / MANIFEST
    tracked = subprocess.run(["git", "-C", str(repo), "ls-files", "--error-unmatch", MANIFEST],
                             capture_output=True).returncode == 0
    results.append(("manifest", path.is_file() and tracked,
                    "" if tracked else f"{MANIFEST} missing at the root or not tracked by git"))
    try:
        data = yaml.safe_load(path.read_text()) if path.is_file() else {}
    except yaml.YAMLError as exc:
        data, results[0] = {}, ("manifest", False, f"invalid YAML: {exc}")
    data = data if isinstance(data, dict) else {}
    pkg = data.get("package") or {}
    name = str(pkg.get("name", ""))

    expected = expected_repo_name(name) if name else ""
    name_ok = bool(NAME_RE.match(name)) and repo.name == expected
    results.append(("name", name_ok, "" if name_ok else
                    f"package.name '{name}' must match the repository name (expected "
                    f"repository '{expected}', found '{repo.name}')"))

    missing = [key for key, value in (
        ("manifestVersion", data.get("manifestVersion")), ("package.name", name),
        ("package.version", pkg.get("version")), ("package.description", pkg.get("description")),
        ("package.license", pkg.get("license")), ("start", data.get("start"))) if not value]
    version = str(pkg.get("version", ""))
    if version and not VERSION_RE.match(version):
        missing.append("package.version (not semantic)")
    if not isinstance(data.get("manifestVersion"), int) or data.get("manifestVersion", 0) < 1:
        missing.append("manifestVersion (integer >= 1)")
    results.append(("fields", not missing, ", ".join(sorted(set(missing)))))

    maintainers = pkg.get("maintainers") or []
    bad = [m for m in maintainers if not MAINTAINER_RE.match(str(m))]
    results.append(("maintainers", bool(maintainers) and not bad,
                    "no maintainers" if not maintainers else
                    "" if not bad else f"not 'Name <email>': {bad}"))

    caps = data.get("capabilities") or []
    names = [c.get("name", "") for c in caps if isinstance(c, dict)]
    problems = [f"unknown contract {n}" for n in names if n not in contracts]
    problems += [f"lifecycle Driver declared: {n}" for n in names
                 if n.endswith("/driver") or n.startswith("robonix/lifecycle/")]
    problems += [f"package-local definition: {c['name']}" for c in caps
                 if isinstance(c, dict) and (c.get("path") or c.get("definition"))]
    if len(names) != len(set(names)):
        problems.append("duplicate capability")
    if not names:
        problems.append("no capabilities declared")
    results.append(("contracts", not problems, "; ".join(problems)))

    dep_problems = []
    for dep in data.get("depends") or []:
        sources = [k for k in ("path", "url") if isinstance(dep, dict) and dep.get(k)]
        if not isinstance(dep, dict) or not dep.get("name") or len(sources) != 1:
            dep_problems.append(f"{dep!r}: needs a name and exactly one of path or url")
        elif dep.get("path") and not (repo / dep["path"]).exists():
            dep_problems.append(f"{dep['name']}: path not found")
    results.append(("depends", not dep_problems, "; ".join(dep_problems)))
    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", type=Path, default=HERE.parent)
    parser.add_argument("--capabilities-dir", type=Path)
    args = parser.parse_args(argv)
    try:
        contracts = known_contracts(args.capabilities_dir)
        results = run_checks(args.repo.resolve(), contracts)
    except (OSError, subprocess.SubprocessError) as exc:
        print(f"catalog_check: setup error: {exc}", file=sys.stderr)
        return 2
    for number, (check, ok, detail) in enumerate(results, 1):
        print(f"{'PASS' if ok else 'FAIL'} {number} {check}" + (f": {detail}" if detail else ""))
    failed = sum(not ok for _, ok, _ in results)
    print(f"catalog_check: {len(results) - failed}/{len(results)} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
