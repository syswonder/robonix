#!/usr/bin/env python3
"""Restore Hub-hosted named-action weights and check upstream file hashes."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    entries = json.loads((ROOT / "stunt-assets.lock.json").read_text())["assets"]
    for item in entries:
        target = ROOT / ".runtime/stunt-assets" / item["path"]
        if not target.is_file() or hashlib.sha256(target.read_bytes()).hexdigest() != item["sha256"]:
            subprocess.run([sys.executable, str(ROOT / "scripts/fetch-assets.py")], check=True)
            break
    for item in entries:
        target = ROOT / ".runtime/stunt-assets" / item["path"]
        if hashlib.sha256(target.read_bytes()).hexdigest() != item["sha256"]:
            raise RuntimeError("Named-action weight SHA-256 mismatch: " + item["path"])
        print("verified " + item["path"])


if __name__ == "__main__":
    main()
