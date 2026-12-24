#!/usr/bin/env python3
"""Check that the files shared by every Slamware chassis package are identical.

Compares this repository's working tree with another package repository,
either its working tree or one of its commits, and prints both SHA-256 hashes.
Usage: python3 tools/shared_files.py OTHER_REPO [--ref COMMIT]
Exit code 0 = identical, 1 = different or missing, 2 = setup error.
"""
from __future__ import annotations

import argparse
import hashlib
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
# Files and directories that must be byte-for-byte identical in every package.
SHARED = ("spec/BEHAVIOR.md", "tests/conformance", "tools/leakscan.py",
          "tools/leakscan_rules.json", "tests/test_leakscan.py")


def _local(repo: Path) -> dict[str, str]:
    out = {}
    for entry in SHARED:
        path = repo / entry
        files = sorted(p for p in path.rglob("*.py")) if path.is_dir() else [path]
        for file in files:
            if file.is_file():
                out[file.relative_to(repo).as_posix()] = hashlib.sha256(
                    file.read_bytes()).hexdigest()
    return out


def _at_commit(repo: Path, ref: str) -> dict[str, str]:
    names = subprocess.run(["git", "-C", str(repo), "ls-tree", "-r", "--name-only", ref,
                            "--", *SHARED], capture_output=True, check=True, text=True)
    out = {}
    for name in names.stdout.split("\n"):
        if name and (name.endswith(".py") or name in SHARED):
            blob = subprocess.run(["git", "-C", str(repo), "show", f"{ref}:{name}"],
                                  capture_output=True, check=True).stdout
            out[name] = hashlib.sha256(blob).hexdigest()
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("other", type=Path)
    parser.add_argument("--ref", help="compare against this commit of OTHER")
    parser.add_argument("--repo", type=Path, default=HERE.parent)
    args = parser.parse_args(argv)
    try:
        mine = _local(args.repo)
        theirs = _at_commit(args.other, args.ref) if args.ref else _local(args.other)
    except (OSError, subprocess.CalledProcessError) as exc:
        print(f"shared_files: setup error: {exc}", file=sys.stderr)
        return 2
    differ = 0
    for name in sorted(set(mine) | set(theirs)):
        a, b = mine.get(name, "missing"), theirs.get(name, "missing")
        differ += a != b
        print(f"{'same' if a == b else 'DIFF'}  {name}\n      this  {a}\n      other {b}")
    print(f"shared_files: {len(set(mine) | set(theirs)) - differ} same, {differ} different")
    return 1 if differ or not mine else 0


if __name__ == "__main__":
    sys.exit(main())
