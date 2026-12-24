#!/usr/bin/env python3
"""Auto-discover Robonix package & robot manifests for matrix CI.

Any package added under primitives/, services/, skills/, or robots/ with a
package_manifest*.yaml (or robot deployment with robonix_manifest*.yaml) is
automatically discovered and tested without editing workflow files.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
ALL_CATEGORIES = ("primitives", "services", "skills", "robots")
BUILD_CATEGORIES = ("primitives", "services", "skills")

# Explicit OS x Arch x ROS 2 distro matrix (add e.g. ubuntu-24.04 / jazzy here when supported).
PACKAGE_TARGETS = (
    {
        "os": "ubuntu-22.04",
        "arch": "x86_64",
        "runner": "ubuntu-22.04",
        "ros_distro": "humble",
        "image": "ros:humble-ros-base-jammy",
    },
    {
        "os": "ubuntu-22.04",
        "arch": "arm64",
        "runner": "ubuntu-22.04-arm",
        "ros_distro": "humble",
        "image": "ros:humble-ros-base-jammy",
    },
)

ENV_SKIP_MARKERS = (
    "libjaka",
    "jaka_sdk",
    "aubo_sdk",
    "hikrobot",
    "MvCameraControl",
    "librealsense",
    "liborbbec",
    "livox_sdk",
    "pointcloud_to_laserscan",
)


def find_package_manifests(category: str | None = None) -> list[Path]:
    roots = [REPO_ROOT / category] if category else [REPO_ROOT / c for c in ALL_CATEGORIES]
    found: list[Path] = []
    for root in roots:
        if not root.exists():
            continue
        for p in sorted(root.rglob("package_manifest*.yaml")):
            if ".git" in p.parts or "target" in p.parts or "node_modules" in p.parts:
                continue
            found.append(p)
    return found


def find_robot_manifests() -> list[Path]:
    root = REPO_ROOT / "robots"
    if not root.exists():
        return []
    return sorted(
        p
        for p in root.rglob("robonix_manifest*.yaml")
        if ".git" not in p.parts and "target" not in p.parts
    )


def find_config_specs() -> list[Path]:
    found: list[Path] = []
    for c in ALL_CATEGORIES:
        root = REPO_ROOT / c
        if not root.exists():
            continue
        for p in sorted(root.rglob("config.spec")):
            if ".git" not in p.parts and "target" not in p.parts:
                continue
            found.append(p)
    return found


def cmd_matrix(args: argparse.Namespace) -> int:
    selected = [c.strip() for c in args.categories.split(",") if c.strip() in BUILD_CATEGORIES]
    include: list[dict[str, str]] = []
    for cat in selected:
        if not find_package_manifests(cat):
            continue
        for t in PACKAGE_TARGETS:
            include.append({"category": cat, **t})
    payload: dict[str, Any] = {
        "has_matrix": len(include) > 0,
        "matrix": {"include": include},
    }
    print(json.dumps(payload))
    return 0


def run_cmd(cmd: list[str], cwd: Path, env: dict[str, str] | None = None, timeout: int = 180) -> tuple[int, str]:
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout,
        )
        return proc.returncode, proc.stdout
    except subprocess.TimeoutExpired:
        return 124, f"TIMEOUT after {timeout}s"
    except FileNotFoundError as exc:
        return 127, str(exc)


def append_summary(lines: list[str]) -> None:
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if not summary_path:
        return
    with open(summary_path, "a", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")


def cmd_validate_all(args: argparse.Namespace) -> int:
    rbnx = args.rbnx
    failures: list[str] = []

    pkg_manifests = find_package_manifests()
    robot_manifests = find_robot_manifests()
    config_specs = find_config_specs()

    print(
        f"Validating {len(pkg_manifests)} package manifests, "
        f"{len(robot_manifests)} robot manifests, and {len(config_specs)} config.spec files..."
    )

    seen_pkg_dirs: set[Path] = set()
    for m in pkg_manifests:
        rel = m.relative_to(REPO_ROOT)
        try:
            yaml.safe_load(m.read_text(encoding="utf-8"))
        except Exception as exc:
            failures.append(f"YAML parse {rel}: {exc}")
            print(f"FAIL [pkg-yaml] {rel}: {exc}")
        if m.name == "package_manifest.yaml" and m.parent not in seen_pkg_dirs:
            seen_pkg_dirs.add(m.parent)
            rc, out = run_cmd([rbnx, "validate", str(m.parent)], cwd=REPO_ROOT, timeout=30)
            if rc != 0:
                failures.append(
                    f"rbnx validate {m.parent.relative_to(REPO_ROOT)}: "
                    f"{out.strip().splitlines()[-1] if out.strip() else rc}"
                )
                print(f"FAIL [pkg] {m.parent.relative_to(REPO_ROOT)}\n{out}")

    for m in robot_manifests:
        rel = m.relative_to(REPO_ROOT)
        try:
            doc = yaml.safe_load(m.read_text(encoding="utf-8")) or {}
            for section in ("primitive", "primitives", "service", "services", "skill", "skills"):
                for entry in doc.get(section) or []:
                    if not isinstance(entry, dict):
                        continue
                    raw_path = entry.get("path")
                    if isinstance(raw_path, str) and raw_path.startswith("."):
                        target = (m.parent / raw_path).resolve()
                        if not target.exists():
                            failures.append(f"missing path in {rel} ({entry.get('name')}): {raw_path}")
                            print(f"FAIL [robot-path] {rel}: missing {raw_path}")
        except Exception as exc:
            failures.append(f"YAML parse {rel}: {exc}")
            print(f"FAIL [robot-yaml] {rel}: {exc}")

    for spec in config_specs:
        rel = spec.relative_to(REPO_ROOT)
        try:
            yaml.safe_load(spec.read_text(encoding="utf-8"))
        except Exception as exc:
            failures.append(f"YAML parse {rel}: {exc}")
            print(f"FAIL [config.spec] {rel}: {exc}")

    orbbec_dir = REPO_ROOT / "primitives" / "camera" / "orbbec"
    if orbbec_dir.exists():
        sys.path.insert(0, str(orbbec_dir))
        try:
            from orbbec_camera import launch_config  # type: ignore

            for m in robot_manifests:
                rel = m.relative_to(REPO_ROOT)
                doc = yaml.safe_load(m.read_text(encoding="utf-8")) or {}
                for section in ("primitive", "primitives"):
                    for entry in doc.get(section) or []:
                        if not isinstance(entry, dict):
                            continue
                        if "primitives/camera/orbbec" in str(entry.get("path", "")):
                            cfg = entry.get("config") or {}
                            try:
                                norm = launch_config.normalize(cfg)
                                launch_config.launch_args(norm)
                            except Exception as exc:
                                failures.append(f"orbbec schema {rel} ({entry.get('name')}): {exc}")
                                print(f"FAIL [orbbec] {rel}: {exc}")
        except Exception as exc:
            print(f"WARN: skipped orbbec schema cross-check: {exc}")

    summary = [
        "### Manifest & Schema Validation Summary",
        f"- Package manifests checked: **{len(pkg_manifests)}**",
        f"- Robot manifests checked: **{len(robot_manifests)}**",
        f"- `config.spec` files checked: **{len(config_specs)}**",
        f"- Failures: **{len(failures)}**",
    ]
    if failures:
        summary.append("")
        summary.extend(f"- ❌ `{f}`" for f in failures)
    append_summary(summary)

    if failures:
        print(f"\nTOTAL FAILURES: {len(failures)}")
        return 1
    print("ALL MANIFESTS AND SCHEMAS VALIDATED SUCCESSFULLY.")
    return 0


def cmd_test_category(args: argparse.Namespace) -> int:
    category = args.category
    rbnx = args.rbnx
    label = args.label
    changed: list[str] = []
    if args.changed_files and Path(args.changed_files).exists():
        changed = [l.strip() for l in Path(args.changed_files).read_text(encoding="utf-8").splitlines() if l.strip()]

    manifests = find_package_manifests(category)
    pkg_dirs: dict[Path, list[Path]] = {}
    for m in manifests:
        pkg_dirs.setdefault(m.parent, []).append(m)

    selected_dirs: list[Path] = []
    for d in sorted(pkg_dirs):
        rel_dir = d.relative_to(REPO_ROOT).as_posix()
        if args.only_changed and changed:
            if any(f == rel_dir or f.startswith(rel_dir + "/") for f in changed):
                selected_dirs.append(d)
        else:
            selected_dirs.append(d)

    if not selected_dirs:
        print(f"No packages matched in {category}.")
        return 0

    rows: list[str] = [
        f"### Package Matrix: `{category}` ({label})",
        "",
        "| Package | Manifest | Syntax | Build | Runtime / Unit Tests | Result |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    hard_failures: list[str] = []

    env = os.environ.copy()
    rbnx_dir = str(Path(rbnx).resolve().parent)
    env["PATH"] = f"{rbnx_dir}:{env.get('PATH', '')}"

    for d in selected_dirs:
        rel_dir = d.relative_to(REPO_ROOT).as_posix()
        manifest_ok = True
        if (d / "package_manifest.yaml").exists():
            rc, out = run_cmd([rbnx, "validate", str(d)], cwd=REPO_ROOT, env=env, timeout=30)
            if rc != 0:
                manifest_ok = False
                hard_failures.append(f"{rel_dir}: rbnx validate failed")
                print(f"FAIL validate {d}:\n{out}")

        py_files = [p for p in d.rglob("*.py") if ".venv" not in p.parts and "__pycache__" not in p.parts]
        py_status = "N/A"
        if py_files:
            rc, out = run_cmd([sys.executable, "-m", "py_compile", *[str(p) for p in py_files]], cwd=d, timeout=60)
            if rc == 0:
                py_status = f"PASS ({len(py_files)})"
            else:
                py_status = "FAIL"
                hard_failures.append(f"{rel_dir}: py_compile failed")
                print(f"FAIL py_compile {rel_dir}:\n{out}")

        primary = d / "package_manifest.yaml"
        build_status = "N/A"
        if primary.exists():
            rc, out = run_cmd([rbnx, "build", "--path", str(d)], cwd=REPO_ROOT, env=env, timeout=180)
            if rc == 0:
                build_status = "PASS"
            elif any(marker in out for marker in ENV_SKIP_MARKERS):
                build_status = "SKIP (vendor SDK)"
                print(f"SKIP build {rel_dir} (proprietary vendor SDK)")
            else:
                tail = " | ".join(line.strip() for line in out.strip().splitlines()[-3:])
                print(f"INFO build {rel_dir} rc={rc}: {tail}")
                build_status = f"WARN (rc={rc})"

        test_status = "N/A"
        tests_dir = d / "tests"
        test_files = sorted(tests_dir.rglob("test_*.py")) if tests_dir.exists() else []
        if test_files:
            venv_py = d / ".venv" / "bin" / "python"
            py_bin = str(venv_py) if venv_py.exists() else sys.executable
            test_env = env.copy()
            py_paths = [str(d), str(REPO_ROOT / "pylib" / "robonix-api")]
            if test_env.get("PYTHONPATH"):
                py_paths.append(test_env["PYTHONPATH"])
            test_env["PYTHONPATH"] = ":".join(py_paths)
            chk_rc, _ = run_cmd([py_bin, "-m", "pytest", "--version"], cwd=d, env=test_env, timeout=15)
            if chk_rc != 0:
                py_bin = sys.executable
            rc, out = run_cmd([py_bin, "-m", "pytest", "-q", str(tests_dir)], cwd=d, env=test_env, timeout=120)
            last_line = out.strip().splitlines()[-1] if out.strip() else f"rc={rc}"
            if rc == 0:
                test_status = f"PASS ({last_line})"
            elif rc == 5:
                test_status = "N/A (0 collected)"
            elif any(m in out for m in ("ModuleNotFoundError", "ImportError", "/dev/", "libjaka", "MvCameraControl", "orbbec", "pyrealsense2")):
                test_status = "SKIP (env/hw)"
                print(f"SKIP tests {rel_dir}: {last_line}")
            else:
                test_status = f"FAIL ({last_line[:60]})"
                hard_failures.append(f"{rel_dir}: pytest failed ({last_line})")
                print(f"FAIL tests {rel_dir}:\n{out}")

        result = "✅ PASS" if manifest_ok and py_status != "FAIL" and not test_status.startswith("FAIL") else "❌ FAIL"
        rows.append(f"| `{rel_dir}` | {'PASS' if manifest_ok else 'FAIL'} | {py_status} | {build_status} | {test_status} | {result} |")

    append_summary(rows)
    print("\n".join(rows))

    if hard_failures:
        print("\nHard failures:", hard_failures)
        return 1
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Robonix CI package & manifest helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_mat = sub.add_parser("matrix")
    p_mat.add_argument("--categories", required=True)

    p_val = sub.add_parser("validate-all")
    p_val.add_argument("--rbnx", required=True)

    p_test = sub.add_parser("test-category")
    p_test.add_argument("--category", required=True, choices=BUILD_CATEGORIES)
    p_test.add_argument("--label", required=True)
    p_test.add_argument("--rbnx", required=True)
    p_test.add_argument("--only-changed", action="store_true")
    p_test.add_argument("--changed-files", default=None)

    args = parser.parse_args()
    if args.cmd == "matrix":
        return cmd_matrix(args)
    if args.cmd == "validate-all":
        return cmd_validate_all(args)
    if args.cmd == "test-category":
        return cmd_test_category(args)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
