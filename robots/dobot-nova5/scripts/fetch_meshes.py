#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Install the pinned Nova5 model without replacing an existing mesh tree."""
import argparse
import hashlib
import io
import json
import math
import os
import re
from pathlib import Path
import struct
import tempfile
from urllib.request import urlopen
import zipfile


BASE = Path(__file__).resolve().parents[1]
HUB = "https://hub.robonix.cn/download/robot-assets/robot_mesh/"
SOURCE = "https://codeload.github.com/syswonder/robot-dobot-nova5/zip/"


def checked_zip(stream, spec):
    data = stream.read(spec["bytes"] + 1)
    if len(data) != spec["bytes"] or hashlib.sha256(data).hexdigest() != spec["sha256"]:
        raise ValueError("Unexpected Nova5 archive size or SHA-256")
    return data


def archive_bytes(spec, archive, offline, prefix):
    cache = Path(os.environ.get("ROBONIX_ASSETS_CACHE", Path.home() / ".cache/robonix/assets"))
    cached = cache / (spec["sha256"] + ".zip")
    if archive or cached.exists():
        with (archive or cached).open("rb") as stream:
            return checked_zip(stream, spec)
    if offline:
        raise ValueError(f"No cached archive at {cached}. Supply --archive PATH to install offline.")
    if not spec["url"].startswith(prefix):
        raise ValueError("Unexpected Nova5 archive origin")
    with urlopen(spec["url"], timeout=30) as response:
        if not response.geturl().startswith("https://"):
            raise ValueError("Insecure archive redirect")
        data = checked_zip(response, spec)

    cache.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=cache) as temp:
        pending = Path(temp) / cached.name
        pending.write_bytes(data)
        pending.replace(cached)
    return data


def adapter_115mm(original):
    """Translate the two crossbar edges of the pinned 139 mm plate by 24 mm."""
    # Binary STL uses an 80-byte header, a count and 50 bytes per triangle.
    plate = bytearray(original)
    plate[:80] = bytes(80)
    for start in range(84, len(plate), 50):
        points = []
        for offset in (start + 12, start + 24, start + 36):
            x, = struct.unpack_from("<f", plate, offset)
            if x < -0.080:
                struct.pack_into("<f", plate, offset, x + 0.024)
            points.append(struct.unpack_from("<3f", plate, offset))
        a, b, c = points
        u, v, w = (j - i for i, j in zip(a, b))
        x, y, z = (j - i for i, j in zip(b, c))
        normal = (v * z - w * y, w * x - u * z, u * y - v * x)
        length = math.hypot(*normal)
        struct.pack_into("<3f", plate, start, *(n / length for n in normal))
    return plate


def verify(model, files):
    for name, digest in files.items():
        path = model / name
        if path.resolve() != path or not path.is_file():
            raise ValueError(f"Missing or linked mesh asset: {path}")
        actual = hashlib.sha256()
        with path.open("rb") as stream:
            while chunk := stream.read(128 * 1024):
                actual.update(chunk)
        if actual.hexdigest() != digest:
            raise ValueError(f"SHA-256 mismatch for {path}")


def validate_archive(spec):
    if not re.fullmatch(r"[0-9a-f]{64}", spec["sha256"]) or not 0 < spec["bytes"] <= 512 * 1024**2:
        raise ValueError("Invalid archive SHA-256 or length")


def install(*, archive=None, offline=False, check=False):
    spec = json.loads((BASE / "config/assets.json").read_text())
    validate_archive(spec)
    for name in spec["files"]:
        path = Path(name)
        if not name.startswith("meshes/") or ".." in path.parts or str(path) != name:
            raise ValueError(f"Invalid mesh path: {name}")
    model = BASE / "model"
    target = model / "meshes"
    if model.is_symlink() or target.is_symlink():
        raise ValueError("Refusing a linked model or mesh directory")
    if check or target.exists():
        if archive:
            archive_bytes(spec, archive, offline, HUB)
        verify(model, spec["files"])
        return

    # Prefer the published Hub bundle or an explicit offline copy. Never
    # substitute a different source after a failed download or checksum.
    source = not archive and not spec.get("url")
    origin = spec["source"] if source else spec
    if source:
        validate_archive(origin)
    data = archive_bytes(origin, archive, offline, SOURCE if source else HUB)
    # Stage the meshes so a failed check leaves no partial installation.
    with tempfile.TemporaryDirectory(dir=model) as temp, zipfile.ZipFile(io.BytesIO(data)) as z:
        if source:
            revision = origin["url"].removeprefix(SOURCE)
            prefix = f"robot-dobot-nova5-{revision}/model/"
        else:
            prefix = ""
            expected = [*spec["files"], "asset_manifest.yaml", "LICENSE"]
            if sorted(z.namelist()) != sorted(expected):
                raise ValueError("Unexpected Nova5 archive contents")
        for name in spec["files"]:
            dest = Path(temp) / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            content = z.read(prefix + name)
            if source and name == "meshes/white_adapter.stl":
                content = adapter_115mm(content)
            dest.write_bytes(content)
        verify(Path(temp), spec["files"])
        (Path(temp) / "meshes").rename(target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--archive", type=Path, help="Use a local ZIP without network access")
    source.add_argument("--offline", action="store_true", help="Only use installed files or the cache")
    source.add_argument("--check", action="store_true", help="Verify installed files without writing")
    try:
        install(**vars(parser.parse_args()))
    except (ValueError, OSError, KeyError, zipfile.BadZipFile) as error:
        parser.exit(1, f"Nova5 meshes: {error}\n")
    print("Nova5 meshes verified")
