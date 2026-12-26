#!/usr/bin/env python3
"""Install checksum-verified model files from Hub or an offline directory."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parent.parent


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def install(asset, cache, source_dir=None, root=ROOT):
    target = (root / asset["target"]).resolve()
    if not target.is_relative_to(root.resolve()):
        raise ValueError("Asset target is outside the robot directory")
    cache.mkdir(parents=True, exist_ok=True)
    cached = cache / asset["sha256"]
    if not cached.exists():
        with tempfile.NamedTemporaryFile(dir=cache, delete=False) as output:
            temporary = Path(output.name)
            try:
                if source_dir is not None:
                    source = (source_dir / asset["filename"]).open("rb")
                else:
                    if not asset["url"]:
                        raise ValueError(f"{asset['id']}: add the approved Hub URL to config/assets.json first")
                    source = urllib.request.urlopen(asset["url"], timeout=60)
                with source:
                    remaining = asset["bytes"]
                    while block := source.read(min(1024 * 1024, remaining + 1)):
                        remaining -= len(block)
                        if remaining < 0:
                            raise ValueError(f"{asset['id']}: download exceeds the recorded size")
                        output.write(block)
                output.close()
                if sha256(temporary) != asset["sha256"]:
                    raise ValueError(f"{asset['id']}: SHA-256 mismatch")
                temporary.replace(cached)
            finally:
                output.close()
                temporary.unlink(missing_ok=True)
    if cached.stat().st_size != asset["bytes"] or sha256(cached) != asset["sha256"]:
        raise ValueError(f"Corrupt cache entry: {cached}; remove it and retry")
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(cached, target)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, help="Directory containing the recorded asset filenames")
    args = parser.parse_args()
    cache = Path(os.environ.get("ROBONIX_ASSETS_CACHE", Path.home() / ".cache/robonix/assets"))
    for asset in json.loads((ROOT / "config/assets.json").read_text(encoding="utf-8"))["assets"]:
        print(install(asset, cache, args.source_dir))


if __name__ == "__main__":
    main()
