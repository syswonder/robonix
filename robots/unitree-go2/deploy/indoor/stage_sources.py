"""Build an isolated copy of the tracked monorepo and pinned external sources.

Only the indoor copy receives the Go2-specific patches. Local mirrors supplied
via --sources are read with git archive and never modified.
"""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import yaml
from paths import home

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SOURCES = json.loads((HERE / "sources.json").read_text())
REPO = ROOT.parents[1]
ROBOT = Path("robots/unitree-go2")
OVERLAYS = {
    "robonix": ".",
    "robot_description": "primitives/description/robot_description",
    "mapping": "services/mapping",
    "navigation": "services/navigation",
}


def current_manifest(package):
    """Bridge the Go2 and scan-converter package descriptors to Robonix 1.2."""
    path = package / "package_manifest.yaml"
    data = yaml.safe_load(path.read_text())
    for cap in data["capabilities"]:
        if cap["name"].endswith("/driver"):
            cap.update(name="robonix/lifecycle/driver", transport="grpc")
        else:
            cap["transport"] = "ros2"
        if package.name == "service-pcld2lscan-rbnx" and cap["name"].endswith("/scan"):
            cap["path"] = "capabilities/scan.v1.toml"
            if not (package / cap["path"]).is_file():
                raise FileNotFoundError(package / cap["path"])
    (package / "package_manifest.indoor.yaml").write_text(yaml.safe_dump(data, sort_keys=False))


def native_manifest(package):
    """Keep the registered service ID and use the upstream host-ROS commands."""
    native = yaml.safe_load((package / "package_manifest.jetson-native.yaml").read_text())
    catalog = yaml.safe_load((package / "package_manifest.yaml").read_text())
    # The native variants still carry earlier display names. Take the public
    # package metadata from the same revision, preserving the deployment IDs.
    native["package"] = catalog["package"]
    for cap in native["capabilities"]:
        if cap["name"].endswith("/driver"):
            cap.update(name="robonix/lifecycle/driver", transport="grpc")
    if package.name == "navigation":
        native["capabilities"].append(
            dict(name="robonix/service/navigation/navigate/through", transport="grpc")
        )
    if package.name == "mapping":
        # These contracts are registered on both transports by atlas_bridge.
        registered = {c["name"] for c in native["capabilities"]}
        for method in ("get_pose", "get_mode", "reset_map", "delete_map"):
            name = "robonix/service/map/" + method
            if name not in registered:
                native["capabilities"].append(dict(name=name, transport=["mcp", "grpc"]))
    (package / "package_manifest.indoor.yaml").write_text(yaml.safe_dump(native, sort_keys=False))


def export_tree(path, destination, mirror):
    spec = SOURCES[path]
    sha = spec["commit"]
    print(f"  {spec['repo']} @ {sha[:12]}", flush=True)
    destination.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        tmp = Path(tmp)
        if mirror is not None:
            source = mirror / path
            if not (source / ".git").exists() and (mirror / Path(path).name).exists():
                source = mirror / Path(path).name
            if not source.is_dir():
                raise FileNotFoundError(f"Missing local source {source} at {sha}")
        else:
            source = tmp / "fetch"
            subprocess.run(["git", "init", "--quiet", "--bare", source], check=True)
            subprocess.run(
                [
                    "git",
                    "-C",
                    source,
                    "fetch",
                    "--no-tags",
                    "--depth=1",
                    f"https://github.com/{spec['repo']}.git",
                    sha,
                ],
                check=True,
            )
        resolved = subprocess.check_output(
            ["git", "-C", source, "rev-parse", "--verify", sha + "^{commit}"], text=True
        ).strip()
        if resolved != sha:
            raise RuntimeError(f"Unexpected revision for {path}: {resolved}")
        archive = tmp / "src.tar"
        subprocess.run(["git", "-C", source, "archive", "--output", archive, sha], check=True)
        subprocess.run(["tar", "-xf", archive, "-C", destination], check=True)


def apply_patch(name, path):
    patch = HERE / "patches" / (name + ".patch")
    if patch.exists():
        subprocess.run(
            ["git", "apply", "--no-index", "--whitespace=error", patch], cwd=path, check=True
        )


def repo_files():
    # Cover the Rust and uv workspaces, including their shared IDL submodules.
    # Leave other robot checkouts, user maps and all generated files alone.
    paths = [
        "Cargo.toml", "Cargo.lock", "pyproject.toml", "uv.lock", "README.md", "LICENSE",
        "pylib", "capabilities", "system", "tools", "services", "scripts",
        "primitives/description/robot_description", "primitives/audio/client_bridge",
        ROBOT / "primitives/go2_chassis", ROBOT / "primitives/go2_sensors",
        ROBOT / "robonix_manifest.yaml", ROBOT / "scripts/build_robonix_ros2_overlay.sh",
        ROBOT / "scripts/staged_nav2_goal_dispatch.py", ROBOT / "scripts/validate_staged_nav2_result.py",
    ]
    raw = subprocess.check_output(
        ["git", "-C", REPO, "ls-files", "--recurse-submodules", "-z", "--", *paths]
    )
    files = [Path(os.fsdecode(rel)) for rel in raw.split(b"\0") if rel]
    for name in ("mapping", "navigation"):
        manifest = Path(OVERLAYS[name]) / "package_manifest.jetson-native.yaml"
        if manifest not in files:
            raise FileNotFoundError(f"Missing {manifest} in the Robonix checkout")
    for name in ("common_interfaces", "rcl_interfaces", "unique_identifier_msgs"):
        if not any(p.is_relative_to(Path("capabilities/lib") / name) for p in files):
            raise RuntimeError(f"Initialize {name} with git submodule update --init capabilities/lib/{name}")
    return files


def stage(mirror, client=False):
    dest = home() / "services"
    dest.mkdir(parents=True, exist_ok=True, mode=0o700)
    files = repo_files()
    for name in ["robonix", *SOURCES]:
        if SOURCES.get(name, {}).get("optional") == "client" and not client:
            continue
        key = hashlib.sha256(Path(__file__).read_bytes())
        if name == "robonix":
            for rel in files:
                source = REPO / rel
                key.update(os.fsencode(rel) + b"\0")
                key.update(str(source.lstat().st_mode).encode())
                key.update(os.fsencode(os.readlink(source)) if source.is_symlink() else source.read_bytes())
            for patch in OVERLAYS:
                key.update((HERE / "patches" / (patch + ".patch")).read_bytes())
        else:
            key.update(json.dumps(SOURCES[name], sort_keys=True).encode())
            patch = HERE / "patches" / (name + ".patch")
            if patch.exists():
                key.update(patch.read_bytes())
        out = dest / name
        stamp = out / ".go2-source"
        if stamp.is_file() and stamp.read_text() == key.hexdigest():
            print("  cached", name)
            continue
        if out.exists() and not stamp.is_file():
            raise RuntimeError(f"Unmanaged directory {out}. Select another GO2_INDOOR_HOME.")
        with tempfile.TemporaryDirectory(dir=dest) as tmp:
            tree = Path(tmp) / name
            if name == "robonix":
                for rel in files:
                    (tree / rel).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(REPO / rel, tree / rel, follow_symlinks=False)
                for patch, target in OVERLAYS.items():
                    apply_patch(patch, tree / target)
                for package in ("go2_chassis", "go2_sensors"):
                    current_manifest(tree / ROBOT / "primitives" / package)
                for service in ("mapping", "navigation"):
                    native_manifest(tree / "services" / service)
            else:
                export_tree(name, tree, mirror)
                apply_patch(name, tree)
                if name == "service-pcld2lscan-rbnx":
                    current_manifest(tree)
            (tree / ".go2-source").write_text(key.hexdigest())
            if out.exists():
                previous = Path(tempfile.mkdtemp(prefix="previous-", dir=dest))
                print("  preserving previous build in", previous)
                out.rename(previous / name)
            tree.rename(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sources", type=Path, help="Parent of local Git mirrors (no downloads for these sources)"
    )
    parser.add_argument("--client", action="store_true")
    args = parser.parse_args()
    os.umask(0o077)
    stage(args.sources, args.client)
