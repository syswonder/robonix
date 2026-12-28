"""Resolve deployment packages using the same local/cache layout as rbnx build."""
import os
from pathlib import Path


def source_root(root):
    return Path(os.environ.get("ROBONIX_SOURCE_PATH", root.parents[1]))


def package_path(row, root):
    if row.get("path"):
        path = row["path"].replace("${ROBONIX_SOURCE_PATH}", str(source_root(root)))
        path = root / os.path.expandvars(path)
    elif row.get("url"):
        path = root / "rbnx-boot/cache" / row["name"]
    else:
        raise ValueError(f"{row['name']}: expected path or url")
    if not (path / "package_manifest.yaml").is_file():
        raise FileNotFoundError(f"{row['name']}: missing package at {path}; run rbnx build -f {root / 'robonix_manifest.yaml'} first")
    return path
