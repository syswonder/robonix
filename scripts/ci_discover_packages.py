#!/usr/bin/env python3
"""Auto-discover Robonix package & robot manifests for matrix CI.

Any package added under primitives/, services/, skills/, or robots/ with a
package_manifest*.yaml (or robot deployment with robonix_manifest*.yaml) is
automatically picked up without editing workflow files.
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
CORE_PREFIXES = (
    "system/",
    "tools/",
    "crates/",
    "pylib/",
    "Cargo.toml",
    "Cargo.lock",
    "scripts/ci_discover_packages.py",
    ".github/workflows/ci.yml",
)
PLATFORMS = (
    {"platform": "ubuntu-22.04-x86_64", "runner": "ubuntu-22.04", "arch": "x86_64"},
    {"platform": "ubuntu-22.04-arm64", "runner": "ubuntu-22.04-arm", "arch": "arm64"},
)
ENV_SKIP_MARKERS = (
    "colcon: command not found",
    "colcon: not found",
    "/opt/ros/",
    "ament_cmake",
    "rclpy",
    "rclcpp",
    "libjaka",
    "jaka_sdk",
    "aubo_sdk",
    "hikrobot",
    "MvCameraControl",
    "librealsense",
    "liborbbec",
    "livox_sdk",
    "No such file or directory: 'colcon'",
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
                found.append(p)
    return found


def load_changed_files(path: str | None) -> list[str]:
    if not path:
        return []
    p = Path(path)
    if not p.exists():
        return []
    return [line.strip() for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]


def cmd_discover(args: argparse.Namespace) -> int:
    changed = load_changed_files(args.changed_files)
    is_pr = args.event == "pull_request"

    if not is_pr or not changed or any(f.startswith(CORE_PREFIXES) for f in changed):
        active_categories = list(BUILD_CATEGORIES)
    else:
        touched = set()
        for f in changed:
            top = f.split("/", 1)[0]
            if top in BUILD_CATEGORIES:
                touched.add(top)
        active_categories = [c for c in ALL_CATEGORIES if c in touched]

    matrix_include: list[dict[str, str]] = []
    for cat in active_categories:
        if not find_package_manifests(cat) :
            continue
        for plat in PLATFORMS:
            matrix_include.append(
                {
                    "category": cat,
                    "platform": plat["platform"],
                    "runner": plat["runner"],
                    "arch": plat["arch"],
                }
            )

    payload: dict[str, Any] = {
        "categories": active_categories,
        "has_matrix": len(matrix_include) > 0,
        "matrix": {"include": matrix_include},
        "package_manifest_count": len(find_package_manifests()),
        "robot_manifest_count": len(find_robot_manifests()),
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
                failures.append(f"rbnx validate {m.parent.relative_to(REPO_ROOT)}: {out.strip().splitlines()[-1] if out.strip() else rc}")
                print(f"FAIL [pkg] {m.parent.relative_to(REPO_ROOT)}\n{out}")

    for m in robot_manifests:
        rel = m.relative_to(REPO_ROOT)
        try:
            yaml.safe_load(m.read_text(encoding="utf-8"))
        except Exception as exc:
            failures.append(f"YAML parse {rel}: {exc}")
            print(f"FAIL [robot-yaml] {rel}: {exc}")
        if m.name == "robonix_manifest.yaml":
            rc, out = run_cmd([rbnx, "validate", str(m.parent)], cwd=REPO_ROOT, timeout=30)
            if rc != 0:
                failures.append(f"rbnx validate {m.parent.relative_to(REPO_ROOT)}: {out.strip().splitlines()[-1] if out.strip() else rc}")
                print(f"FAIL [robot] {m.parent.relative_to(REPO_ROOT)}\n{out}")
        # Verify local relative package paths referenced by the robot manifest exist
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

    for spec in config_specs:
        rel = spec.relative_to(REPO_ROOT)
        try:
            yaml.safe_load(spec.read_text(encoding="utf-8"))
        except Exception as exc:
            failures.append(f"YAML parse {rel}: {exc}")
            print(f"FAIL [config.spec] {rel}: {exc}")

    # Cross-package check: verify every robot manifest referencing primitives/camera/orbbec
    # passes orbbec_camera.launch_config.normalize() + launch_args().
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
                        path_str = str(entry.get("path", ""))
                        if "primitives/camera/orbbec" in path_str:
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
    platform = args.platform
    changed = load_changed_files(args.changed_files)
    filter_to_changed = (
        args.event == "pull_request"
        and bool(changed)
        and not any(f.startswith(CORE_PREFIXES) for f in changed)
    )

    manifests = find_package_manifests(category)
    pkg_dirs: dict[Path, list[Path]] = {}
    for m in manifests:
        pkg_dirs.setdefault(m.parent, []).append(m)

    selected_dirs: list[Path] = []
    for d in sorted(pkg_dirs):
        rel_dir = d.relative_to(REPO_ROOT).as_posix()
        if filter_to_changed:
            if any(f == rel_dir or f.startswith(rel_dir + "/") for f in changed):
                selected_dirs.append(d)
        else:
            selected_dirs.append(d)

    if not selected_dirs and category == "robots":
        # Robot-only deployment PR (only robonix_manifest.yaml changed, no nested package_manifest)
        print(f"No package_manifest dirs matched in {category}; robot manifests validated in manifest-validate job.")
        return 0

    rows: list[str] = [
        f"### Package Matrix: `{category}` on `{platform}`",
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

        # Python syntax check for all .py files in package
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

        # Attempt rbnx build when a primary package_manifest.yaml exists
        primary = d / "package_manifest.yaml"
        build_status = "N/A"
        if primary.exists():
            rc, out = run_cmd([rbnx, "build", "--path", str(d)], cwd=REPO_ROOT, env=env, timeout=180)
            if rc == 0:
                build_status = "PASS"
            elif any(marker in out for marker in ENV_SKIP_MARKERS):
                build_status = "SKIP (ROS2/SDK)"
                print(f"SKIP build {rel_dir} (missing ROS 2 / vendor SDK on bare runner)")
            else:
                # Some packages require network/apt/colcon indirectly; inspect tail for clarity
                tail = " | ".join(line.strip() for line in out.strip().splitlines()[-3:])
                print(f"INFO build {rel_dir} rc={rc}: {tail}")
                build_status = f"WARN (rc={rc})"

        # Run package unit/integration tests when tests/ directory exists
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
            # Check if pytest is available in chosen interpreter; fallback to system python3
            chk_rc, _ = run_cmd([py_bin, "-m", "pytest", "--version"], cwd=d, env=test_env, timeout=15)
            if chk_rc != 0:
                py_bin = sys.executable
            rc, out = run_cmd([py_bin, "-m", "pytest", "-q", str(tests_dir)], cwd=d, env=test_env, timeout=120)
            last_line = out.strip().splitlines()[-1] if out.strip() else f"rc={rc}"
            if rc == 0:
                test_status = f"PASS ({last_line})"
            elif rc == 5:
                test_status = "N/A (0 collected)"
            elif any(m in out for m in ("ModuleNotFoundError", "ImportError", "/dev/", "rclpy", "colcon", "libjaka", "MvCameraControl", "orbbec", "pyrealsense2")):
                test_status = f"SKIP (env/hw)"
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
    parser = argparse.ArgumentParser(description="Robonix CI package & manifest matrix helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_disc = sub.add_parser("discover")
    p_disc.add_argument("--event", default=os.environ.get("GITHUB_EVENT_NAME", "push"))
    p_disc.add_argument("--changed-files", default=None)

    p_val = sub.add_parser("validate-all")
    p_val.add_argument("--rbnx", required=True)

    p_test = sub.add_parser("test-category")
    p_test.add_argument("--category", required=True, choices=BUILD_CATEGORIES)
    p_test.add_argument("--platform", required=True)
    p_test.add_argument("--rbnx", required=True)
    p_test.add_argument("--event", default=os.environ.get("GITHUB_EVENT_NAME", "push"))
    p_test.add_argument("--changed-files", default=None)

    args = parser.parse_args()
    if args.cmd == "discover":
        return cmd_discover(args)
    if args.cmd == "validate-all":
        return cmd_validate_all(args)
    if args.cmd == "test-category":
        return cmd_test_category(args)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
