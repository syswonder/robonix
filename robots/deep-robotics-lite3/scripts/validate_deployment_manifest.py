#!/usr/bin/env python3
"""Validate mode-specific safety invariants in a checked-in deployment manifest."""

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import yaml

FORBIDDEN_SIMULATION_KEYS = {"target_ip", "target_port", "local_port", "app_port"}


def walk(value: Any, path: str = "root"):
    if isinstance(value, dict):
        for key, child in value.items():
            yield path, key, child
            yield from walk(child, f"{path}.{key}")
    elif isinstance(value, list):
        for index, child in enumerate(value):
            yield from walk(child, f"{path}[{index}]")


def validate_paths(manifest: dict, directory: Path) -> None:
    """Resolve the same checkout and model references used at boot."""
    root = Path(__file__).resolve().parents[3]

    def resolve(value: str) -> Path:
        return directory / value.replace("${ROBONIX_SOURCE_PATH}", str(root))

    def require(path: Path) -> None:
        if not path.is_file():
            raise SystemExit(f"missing deployment file: {path}")

    for section in ("primitive", "service", "skill"):
        for item in manifest.get(section, []):
            if "path" not in item:
                continue
            if "url" in item or "branch" in item:
                raise SystemExit(f"mixed source settings for {item['name']}")
            package = resolve(item["path"])
            require(package / item.get("manifest", "package_manifest.yaml"))
            for key in ("params_file", "bt_xml_file"):
                if key in item.get("config", {}):
                    require(resolve(item["config"][key]))

    scene = manifest["system"]["scene"]
    if "manifest" in scene:
        require(resolve(scene["manifest"]))
    soma = resolve(manifest["system"]["soma"]["robot_yaml"])
    require(soma)
    body = yaml.safe_load(soma.read_text(encoding="utf-8"))
    model = soma.parent / body["urdf"]["path"]
    require(model)
    tree = ET.parse(model)
    for mesh in tree.iter("mesh"):
        require(model.parent / mesh.attrib["filename"])
    links = {node.attrib["name"] for node in tree.findall("link")}
    for path, key, value in walk(body):
        if key in {"root_link", "urdf_link"} and value not in links:
            raise SystemExit(f"unknown URDF link at {path}.{key}: {value}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", required=True, choices=("hardware", "simulation"))
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()

    manifest = yaml.safe_load(args.manifest.read_text(encoding="utf-8"))
    if not isinstance(manifest, dict):
        raise SystemExit("manifest must be a YAML mapping")

    validate_paths(manifest, args.manifest.resolve().parent)
    lite3 = next(
        (item for item in manifest.get("primitive", []) if item.get("name") == "lite3_quadruped"),
        None,
    )
    if lite3 is None:
        raise SystemExit("manifest has no lite3_quadruped primitive")
    backend = lite3.get("config", {}).get("backend")
    if backend != args.mode:
        raise SystemExit(f"lite3_quadruped backend={backend!r}, expected {args.mode!r}")

    if args.mode == "simulation":
        for path, key, value in walk(manifest):
            if key in FORBIDDEN_SIMULATION_KEYS and value not in (None, ""):
                raise SystemExit(f"simulation manifest contains forbidden {path}.{key}={value!r}")
        env = manifest.get("env", {})
        if str(env.get("ROS_DOMAIN_ID")) != "42":
            raise SystemExit("simulation manifest must use ROS_DOMAIN_ID=42")


if __name__ == "__main__":
    main()
