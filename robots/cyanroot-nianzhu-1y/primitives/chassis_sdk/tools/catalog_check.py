#!/usr/bin/env python3
"""Local run of the Robonix package catalog checks, plus a standard-contract check.

Usage:
    catalog_check.py --capabilities-dir <robonix>/capabilities [--repo PATH] [--entry FILE]

Catalog checks (numbered as the catalog lists them):
  1 package_manifest.yaml at the repository root (repository visibility is
    checked by the catalog itself once the repository is public)
  2 package.name equals the name in the catalog entry file
  3 version, description, license, tags, and maintainers are present
  4 every maintainer is written as "Name <email@domain>"
  5 every capability names a real Robonix contract (a TOML contract id under
    --capabilities-dir)
  6 every dependency resolves (a path inside the repository, or a git url)
Extra check S: only robonix/* contracts, no Driver contract, no duplicates,
no package-local contract definitions.
Exit status: 0 all pass, 1 a check failed, 2 usage error. Needs PyYAML.
"""

import argparse
import re
import sys
from pathlib import Path

import yaml

MAINTAINER = re.compile(r"^[^<>@]+ <[^<>@\s]+@[^<>@\s]+\.[^<>@\s]+>$")
CONTRACT_ID = re.compile(r'^\s*id\s*=\s*"([^"]+)"', re.M)
REQUIRED = ("version", "description", "license", "tags", "maintainers")


def known_contracts(root):
    ids = set()
    for toml in Path(root).rglob("*.toml"):
        match = CONTRACT_ID.search(toml.read_text(encoding="utf-8"))
        if match:
            ids.add(match.group(1))
    return ids


def run_checks(repo, capabilities_dir, entry_file):
    results = []
    manifest_path = repo / "package_manifest.yaml"
    results.append(("1", "manifest at repository root", manifest_path.is_file(), ""))
    if not manifest_path.is_file():
        return results
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8")) or {}
    package = manifest.get("package") or {}
    entry = yaml.safe_load(entry_file.read_text(encoding="utf-8")) if entry_file.is_file() else {}
    name = package.get("name")
    results.append(("2", "package.name matches the catalog entry",
                    bool(name) and name == (entry or {}).get("name"),
                    f"manifest {name!r}, entry {(entry or {}).get('name')!r}"))
    missing = [k for k in REQUIRED if not package.get(k)]
    results.append(("3", "required fields present", not missing, f"missing: {missing}"))
    bad = [m for m in package.get("maintainers") or [] if not MAINTAINER.match(str(m))]
    results.append(("4", "maintainers written as Name <email@domain>", not bad, f"bad: {bad}"))
    caps = [c.get("name") for c in manifest.get("capabilities") or []]
    known = known_contracts(capabilities_dir)
    unknown = [c for c in caps if c not in known]
    results.append(("5", "capabilities name real Robonix contracts",
                    bool(known) and not unknown, f"unknown: {unknown}"))
    unresolved = []
    for dep in manifest.get("depends") or []:
        path, url = dep.get("path"), dep.get("url")
        inside = path and (repo / path).resolve().is_relative_to(repo.resolve())
        if not dep.get("name") or not (url or (inside and (repo / path).exists())):
            unresolved.append(dep.get("name"))
    results.append(("6", "dependencies resolve", not unresolved, f"unresolved: {unresolved}"))
    local = [c.get("name") for c in manifest.get("capabilities") or [] if c.get("path")]
    nonstandard = [c for c in caps if not str(c).startswith("robonix/")]
    drivers = [c for c in caps if str(c).endswith("/driver")]
    dupes = sorted({c for c in caps if caps.count(c) > 1})
    results.append(("S", "standard contracts only, no Driver, no duplicates",
                    not (local or nonstandard or drivers or dupes),
                    f"local: {local}, non-standard: {nonstandard}, driver: {drivers}, "
                    f"duplicates: {dupes}"))
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", default=".")
    parser.add_argument("--capabilities-dir", required=True)
    parser.add_argument("--entry", help="catalog entry file (default tools/catalog_entry.yaml)")
    args = parser.parse_args(argv)
    repo = Path(args.repo).expanduser()
    caps_dir = Path(args.capabilities_dir).expanduser()
    if not caps_dir.is_dir():
        print(f"catalog_check: no such capabilities directory: {caps_dir}", file=sys.stderr)
        return 2
    entry = Path(args.entry) if args.entry else repo / "tools" / "catalog_entry.yaml"
    results = run_checks(repo, caps_dir, entry)
    for number, title, ok, detail in results:
        print(f"{'PASS' if ok else 'FAIL'} {number} {title}" + ("" if ok else f" ({detail})"))
    passed = all(ok for _, _, ok, _ in results) and len(results) == 7
    print(f"catalog_check: {'pass' if passed else 'fail'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
