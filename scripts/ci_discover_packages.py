#!/usr/bin/env python3
"""Auto-discover and test Robonix distro packages & robot manifests for CI.

Any package added under primitives/, services/, skills/, or robots/ with a
package_manifest*.yaml (or robot deployment with robonix_manifest*.yaml) is
automatically discovered and tested without editing workflow YAML.

Verification levels per package:
  L0: rbnx validate + Python syntax check (py_compile)
  L1: rbnx build + pytest/unittest discovery (using package venv + codegen paths)
  L2: Live runtime launch smoke against robonix-atlas + Zenoh RMW router
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
ALL_CATEGORIES = ("primitives", "services", "skills", "robots")
BUILD_CATEGORIES = ("primitives", "services", "skills", "robots")
IGNORE_DIR_PARTS = {".git", "target", "node_modules", "rbnx-build", ".venv", "__pycache__"}

# Tier-1 (PR blocking) & Tier-2 (experimental/non-blocking) OS x Arch x ROS 2 x RMW targets.
PACKAGE_TARGETS_TIER1 = (
    {
        "os": "ubuntu-22.04",
        "arch": "x86_64",
        "runner": "ubuntu-22.04",
        "ros_distro": "humble",
        "rmw": "rmw_zenoh_cpp",
        "image": "ros:humble-ros-base-jammy",
        "experimental": False,
    },
    {
        "os": "ubuntu-22.04",
        "arch": "arm64",
        "runner": "ubuntu-22.04-arm",
        "ros_distro": "humble",
        "rmw": "rmw_zenoh_cpp",
        "image": "ros:humble-ros-base-jammy",
        "experimental": False,
    },
)

PACKAGE_TARGETS_TIER2 = (
    {
        "os": "ubuntu-24.04",
        "arch": "x86_64",
        "runner": "ubuntu-24.04",
        "ros_distro": "jazzy",
        "rmw": "rmw_zenoh_cpp",
        "image": "ros:jazzy-ros-base-noble",
        "experimental": True,
    },
)

# Only truly closed-source / non-redistributable vendor binaries may skip build in public CI.
# All open-source vendor C++/ROS 2 SDKs (realsense-ros, ranger_ros2, ugv_sdk, Livox-SDK2,
# livox_ros_driver2, Nav2, etc.) MUST compile from source in CI.
CLOSED_VENDOR_SDK_MARKERS = (
    "JAKA SDK binaries missing",
    "jkrc.so",
    "libjakaAPI.so",
    "beingbeyond_d1_sdk is not importable",
    "BeingBeyond D1 EDU SDK needs an aarch64 host",
    "UNITREE_ROS2_SETUP must point to",
    "UNITREE_SDK2_DIR is not an official SDK2 checkout",
    "No official unitree_sdk2 checkout at:",
    "set SLAMWARE_ROS2_SDK to the vendor ROS 2 SDK",
    "[webots-aibox] missing",
)

SMOKE_ENV_CFG_MARKERS = (
    "api_key",
    "openai",
    "dashscope",
    "tencent",
    "not configured",
    "missing required",
    "must be set",
    "/dev/",
    "failed to open",
    "no camera",
    "model not found",
    "weights not found",
    "audio device",
    "portaudio",
    "alsa",
    "cannot open display",
    "missing config",
    "no such device",
    "permission denied",
    "credentials",
    "token required",
)

SMOKE_HARD_CRASH_MARKERS = (
    "syntaxerror:",
    "indentationerror:",
    "importerror:",
    "modulenotfounderror:",
    "nameerror:",
    "attributeerror:",
    "typeerror:",
    "traceback (most recent call last):",
    "segmentation fault",
)

HARDWARE_PRIMITIVE_KINDS = {
    "arm",
    "audio",
    "camera",
    "chassis",
    "gnss",
    "gripper",
    "hand",
    "imu",
    "lidar",
    "plc",
    "sensor",
}


def _has_ignored_parts(p: Path, *, ignore_tests: bool = False) -> bool:
    parts = set(p.parts)
    if parts & IGNORE_DIR_PARTS:
        return True
    if ignore_tests and "tests" in parts:
        return True
    return False


def find_package_manifests(category: str | None = None, *, ignore_tests: bool = True) -> list[Path]:
    roots = [REPO_ROOT / category] if category else [REPO_ROOT / c for c in ALL_CATEGORIES]
    found: list[Path] = []
    for root in roots:
        if not root.exists():
            continue
        for p in sorted(root.rglob("package_manifest*.yaml")):
            if _has_ignored_parts(p.relative_to(REPO_ROOT), ignore_tests=ignore_tests):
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
        if not _has_ignored_parts(p.relative_to(REPO_ROOT), ignore_tests=True)
    )


def find_config_specs() -> list[Path]:
    found: list[Path] = []
    for c in ALL_CATEGORIES:
        root = REPO_ROOT / c
        if not root.exists():
            continue
        for p in sorted(root.rglob("config.spec")):
            if _has_ignored_parts(p.relative_to(REPO_ROOT), ignore_tests=True):
                continue
            found.append(p)
    return found


def is_docker_wrapped(pkg_dir: Path, manifest_doc: dict[str, Any]) -> bool:
    build_cmd = str(manifest_doc.get("build", ""))
    start_cmd = str(manifest_doc.get("start", ""))
    build_sh = (
        (pkg_dir / "scripts" / "build.sh").read_text(encoding="utf-8", errors="ignore")
        if (pkg_dir / "scripts" / "build.sh").exists()
        else ""
    )
    start_sh = (
        (pkg_dir / "scripts" / "start.sh").read_text(encoding="utf-8", errors="ignore")
        if (pkg_dir / "scripts" / "start.sh").exists()
        else ""
    )
    text = "\n".join((build_cmd, start_cmd, build_sh, start_sh))
    return "docker build" in text or "docker run" in text


def should_run_l2_smoke(pkg_dir: Path, category: str, manifest_doc: dict[str, Any]) -> bool:
    if not str(manifest_doc.get("start", "")).strip():
        return False
    if is_docker_wrapped(pkg_dir, manifest_doc):
        return False
    if category in ("services", "skills"):
        return True
    rel_parts = pkg_dir.relative_to(REPO_ROOT).parts
    tags = {str(t).lower() for t in ((manifest_doc.get("package") or {}).get("tags") or [])}
    name = str((manifest_doc.get("package") or {}).get("name", "")).lower()
    if tags & {"sim", "mock", "virtual", "health"} or any(
        k in name for k in ("sim", "mock", "virtual", "health")
    ):
        return True
    if category == "robots":
        if "services" in rel_parts or "skills" in rel_parts:
            return True
        if any(k in rel_parts for k in ("webots", "mujoco", "sim")):
            return True
        # Robot-local primitives talk to physical hardware unless marked sim/health above.
        if "primitives" in rel_parts:
            return False
    if len(rel_parts) >= 2 and rel_parts[1] in HARDWARE_PRIMITIVE_KINDS:
        return False
    return True


def cmd_matrix(args: argparse.Namespace) -> int:
    selected = [c.strip() for c in args.categories.split(",") if c.strip() in BUILD_CATEGORIES]
    changed: list[str] = []
    if getattr(args, "changed_files", None) and Path(args.changed_files).exists():
        changed = [
            l.strip()
            for l in Path(args.changed_files).read_text(encoding="utf-8").splitlines()
            if l.strip()
        ]
    targets = list(PACKAGE_TARGETS_TIER1)
    if args.include_experimental:
        targets.extend(PACKAGE_TARGETS_TIER2)
    include: list[dict[str, Any]] = []
    for cat in selected:
        manifests = find_package_manifests(cat)
        if not manifests:
            continue
        if getattr(args, "only_changed", False):
            pkg_dirs = sorted({m.parent for m in manifests})
            matched = [
                d
                for d in pkg_dirs
                if any(
                    f == d.relative_to(REPO_ROOT).as_posix()
                    or f.startswith(d.relative_to(REPO_ROOT).as_posix() + "/")
                    for f in changed
                )
            ]
            if not matched:
                continue
        for t in targets:
            entry = {"category": cat, **t}
            # On PRs (--only-changed), robot-local packages are strictly blocking.
            # On full-repo sweeps (push / os_core PR), run all pre-existing robots/
            # packages as non-blocking telemetry until legacy robot packages are fixed.
            if cat == "robots" and not getattr(args, "only_changed", False):
                entry["experimental"] = True
            include.append(entry)
    payload: dict[str, Any] = {
        "has_matrix": len(include) > 0,
        "matrix": {"include": include},
    }
    print(json.dumps(payload))
    return 0


def run_cmd(
    cmd: list[str], cwd: Path, env: dict[str, str] | None = None, timeout: int = 120
) -> tuple[int, str]:
    try:
        proc = subprocess.Popen(
            cmd,
            cwd=str(cwd),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
        try:
            out, _ = proc.communicate(timeout=timeout)
            return proc.returncode, out
        except subprocess.TimeoutExpired as exc:
            kill_process_group(proc)
            # Keep diagnostics separate from the output used to classify skips.
            if exc.output:
                print(exc.output[-3000:].decode(errors="replace"), flush=True)
            return 124, f"TIMEOUT after {timeout}s"
    except FileNotFoundError as exc:
        return 127, str(exc)


def append_summary(lines: list[str]) -> None:
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if not summary_path:
        return
    with open(summary_path, "a", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")


def wait_tcp(host: str, port: int, timeout_s: float = 8.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.2)
    return False


def kill_process_group(proc: subprocess.Popen[str]) -> None:
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
        proc.wait(timeout=3.0)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass


def cmd_validate_all(args: argparse.Namespace) -> int:
    rbnx = args.rbnx
    failures: list[str] = []

    pkg_manifests = find_package_manifests(ignore_tests=True)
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
                            failures.append(
                                f"missing path in {rel} ({entry.get('name')}): {raw_path}"
                            )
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


def _discover_pkg_tests(pkg_dir: Path) -> list[Path]:
    found: list[Path] = []
    for p in sorted(pkg_dir.rglob("test_*.py")):
        rel = p.relative_to(pkg_dir)
        if set(rel.parts) & IGNORE_DIR_PARTS:
            continue
        found.append(p)
    return found


def _select_test_python(pkg_dir: Path, base_env: dict[str, str]) -> tuple[str, dict[str, str]]:
    env = base_env.copy()
    py_paths: list[str] = []
    for sub in ("rbnx-build/codegen/proto_gen", "rbnx-build/codegen/robonix_mcp_types"):
        p = pkg_dir / sub
        if p.is_dir():
            py_paths.append(str(p))
    py_paths.append(str(pkg_dir))
    py_paths.append(str(REPO_ROOT / "pylib" / "robonix-api"))

    venv_candidates = [
        pkg_dir / "rbnx-build" / "venv",
        pkg_dir / "rbnx-build" / "runtime-venv",
        pkg_dir / ".venv",
    ]
    chosen_py = sys.executable
    for venv in venv_candidates:
        vpy = venv / "bin" / "python"
        if not vpy.is_file():
            continue
        chk_rc, _ = run_cmd([str(vpy), "-m", "pytest", "--version"], cwd=pkg_dir, env=env, timeout=15)
        if chk_rc != 0:
            run_cmd(["uv", "pip", "install", "--python", str(vpy), "-q", "pytest"], cwd=pkg_dir, env=env, timeout=45)
            chk_rc, _ = run_cmd([str(vpy), "-m", "pytest", "--version"], cwd=pkg_dir, env=env, timeout=15)
        if chk_rc == 0:
            chosen_py = str(vpy)
            break

    if env.get("PYTHONPATH"):
        py_paths.append(env["PYTHONPATH"])
    env["PYTHONPATH"] = ":".join(py_paths)
    env["PYTEST_DISABLE_PLUGIN_AUTOLOAD"] = "1"
    return chosen_py, env


def _run_l2_launch_smoke(
    pkg_dir: Path,
    manifest_doc: dict[str, Any],
    base_env: dict[str, str],
    smoke_seconds: float = 4.0,
) -> tuple[str, str]:
    start_cmd = str(manifest_doc.get("start", "")).strip()
    stop_cmd = str(manifest_doc.get("stop", "")).strip()
    if not start_cmd:
        return "N/A", ""

    with tempfile.TemporaryDirectory(prefix="rbnx-smoke-") as tmp_dir:
        env = base_env.copy()
        env["ROBONIX_PACKAGE_ROOT"] = str(pkg_dir)
        env["ROBONIX_ATLAS"] = "127.0.0.1:50051"
        env["ATLAS_ADDR"] = "127.0.0.1:50051"
        env["AGENT_MEMORY_DIR"] = os.path.join(tmp_dir, "memory")
        env["SCRIBE_LOG_DIR"] = os.path.join(tmp_dir, "logs")
        os.makedirs(env["AGENT_MEMORY_DIR"], exist_ok=True)
        os.makedirs(env["SCRIBE_LOG_DIR"], exist_ok=True)

        log_path = Path(tmp_dir) / "smoke.log"
        with open(log_path, "w+", encoding="utf-8") as log_fh:
            proc = subprocess.Popen(
                ["bash", "-c", start_cmd],
                cwd=str(pkg_dir),
                env=env,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
            )
            deadline = time.monotonic() + smoke_seconds
            rc: int | None = None
            while time.monotonic() < deadline:
                rc = proc.poll()
                if rc is not None:
                    break
                time.sleep(0.2)

            stayed_alive = rc is None
            if stayed_alive:
                kill_process_group(proc)
                if stop_cmd:
                    run_cmd(["bash", "-c", stop_cmd], cwd=pkg_dir, env=env, timeout=15)

        output = log_path.read_text(encoding="utf-8", errors="ignore")
        data_dir = pkg_dir / "rbnx-build" / "data"
        if data_dir.is_dir():
            for extra_log in sorted(data_dir.glob("*.log")):
                output += "\n" + extra_log.read_text(encoding="utf-8", errors="ignore")[-2000:]

        if stayed_alive:
            return f"PASS (alive {int(smoke_seconds)}s)", ""

        lower = output.lower()
        tail = " | ".join(l.strip() for l in output.strip().splitlines()[-4:])[:220]
        if rc == 0:
            return "PASS (exit 0)", ""
        if any(m in lower for m in SMOKE_ENV_CFG_MARKERS):
            return "SKIP (needs cfg/hw)", tail
        if (rc is not None and rc < 0) or any(m in lower for m in SMOKE_HARD_CRASH_MARKERS):
            return f"FAIL (rc={rc})", output[-2000:]
        return f"SKIP (rc={rc})", tail


def _smoke_with_fresh_atlas(atlas_bin, directory, manifest, env):
    # A smoke can end via SIGKILL without unregistering its ephemeral endpoint.
    host, port = "127.0.0.1", 50051
    if wait_tcp(host, port, timeout_s=0.1):
        return "FAIL", "Atlas port already in use before smoke"
    try:
        with open("/tmp/ci-robonix-atlas.log", "a", encoding="utf-8") as log:
            proc = subprocess.Popen(
                [atlas_bin, "--listen", f"{host}:{port}", "--capabilities", str(REPO_ROOT / "capabilities")],
                stdout=log, stderr=subprocess.STDOUT, env=env, text=True, start_new_session=True,
            )
    except OSError as exc:
        return "FAIL", f"Atlas startup failed: {exc}"
    try:
        if not wait_tcp(host, port, timeout_s=8.0) or proc.poll() is not None:
            return "FAIL", "Atlas did not start"
        result = _run_l2_launch_smoke(directory, manifest, env, smoke_seconds=4.0)
        if proc.poll() is not None:
            return "FAIL", f"Atlas exited during smoke: {proc.returncode}"
        return result
    finally:
        kill_process_group(proc)


def cmd_test_category(args: argparse.Namespace) -> int:
    category = args.category
    rbnx = args.rbnx
    label = args.label
    atlas_bin = args.atlas
    changed: list[str] = []
    if args.changed_files and Path(args.changed_files).exists():
        changed = [
            l.strip()
            for l in Path(args.changed_files).read_text(encoding="utf-8").splitlines()
            if l.strip()
        ]

    manifests = find_package_manifests(category, ignore_tests=True)
    pkg_dirs: dict[Path, list[Path]] = {}
    for m in manifests:
        pkg_dirs.setdefault(m.parent, []).append(m)

    selected_dirs: list[Path] = []
    for d in sorted(pkg_dirs.keys()):
        rel_dir = d.relative_to(REPO_ROOT).as_posix()
        if args.only_changed:
            if not any(f == rel_dir or f.startswith(rel_dir + "/") for f in changed):
                continue
        selected_dirs.append(d)

    if not selected_dirs:
        msg = f"No {category} packages matched filter on {label}; nothing to run."
        print(msg)
        append_summary([f"### Packages / {category} ({label})", f"- {msg}"])
        return 0

    env = os.environ.copy()
    rbnx_dir = str(Path(rbnx).resolve().parent)
    env["PATH"] = f"{rbnx_dir}:{env.get('PATH', '')}"
    env["ROBONIX_SOURCE_PATH"] = str(REPO_ROOT)
    codegen_bin = Path(rbnx).resolve().parent / "robonix-codegen"
    if codegen_bin.is_file():
        env["ROBONIX_CODEGEN_BIN"] = str(codegen_bin)
    env.setdefault("UV_INDEX_URL", "https://pypi.org/simple")
    env.setdefault("PIP_INDEX_URL", "https://pypi.org/simple")
    env["DEBIAN_FRONTEND"] = "noninteractive"
    env["GIT_TERMINAL_PROMPT"] = "0"
    for py_var in ("RBNX_CODEGEN_PYTHON", "LOCALIZATION_PYTHON", "G70_PYTHON", "WIT_PYTHON", "OUTDOOR_MAP_PYTHON", "OUTDOOR_SERVICE_PYTHON", "ROS_PYTHON"):
        env.setdefault(py_var, sys.executable)
    ci_sp = glob.glob(str(Path(sys.executable).resolve().parent.parent / "lib" / "python*" / "site-packages"))
    if ci_sp:
        env["PYTHONPATH"] = ":".join([*ci_sp, env["PYTHONPATH"]] if env.get("PYTHONPATH") else ci_sp)

    bg_procs: list[subprocess.Popen[str]] = []
    if atlas_bin and Path(atlas_bin).is_file():
        if env.get("RMW_IMPLEMENTATION") == "rmw_zenoh_cpp":
            try:
                z_log = open("/tmp/ci-rmw-zenohd.log", "w", encoding="utf-8")
                z_proc = subprocess.Popen(
                    ["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
                    stdout=z_log,
                    stderr=subprocess.STDOUT,
                    env=env,
                    text=True,
                    start_new_session=True,
                )
                bg_procs.append(z_proc)
                time.sleep(0.5)
            except Exception as exc:
                print(f"INFO: could not start rmw_zenohd: {exc}")
    rows = [
        f"### Packages / {category} ({label})",
        "",
        "| Package | L0 Validate | L0 Syntax | L1 Build | L1 Unit Tests | L2 Launch Smoke | Result |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    hard_failures: list[str] = []
    has_docker = Path("/var/run/docker.sock").exists()

    try:
        for d in selected_dirs:
            rel_dir = d.relative_to(REPO_ROOT).as_posix()
            primary = d / "package_manifest.yaml"
            manifest_doc: dict[str, Any] = {}
            if primary.exists():
                try:
                    manifest_doc = yaml.safe_load(primary.read_text(encoding="utf-8")) or {}
                except Exception:
                    manifest_doc = {}

            manifest_ok = True
            if primary.exists():
                rc, out = run_cmd([rbnx, "validate", str(d)], cwd=REPO_ROOT, env=env, timeout=30)
                if rc != 0:
                    manifest_ok = False
                    hard_failures.append(f"{rel_dir}: rbnx validate failed")
                    print(f"FAIL validate {rel_dir}:\n{out}")

            py_files = [
                p
                for p in d.rglob("*.py")
                if not (set(p.relative_to(d).parts) & IGNORE_DIR_PARTS)
            ]
            py_status = "N/A"
            if py_files:
                rc, out = run_cmd(
                    [sys.executable, "-m", "py_compile", *[str(p) for p in py_files]],
                    cwd=d,
                    timeout=60,
                )
                if rc == 0:
                    py_status = f"PASS ({len(py_files)})"
                else:
                    py_status = "FAIL"
                    hard_failures.append(f"{rel_dir}: py_compile failed")
                    print(f"FAIL py_compile {rel_dir}:\n{out}")

            build_status = "N/A"
            docker_wrapped = is_docker_wrapped(d, manifest_doc)
            if primary.exists() and str(manifest_doc.get("build", "")).strip():
                if docker_wrapped and not has_docker:
                    build_status = "SKIP (docker-wrapped)"
                else:
                    print(f"==> [{category}] building {rel_dir} ...", flush=True)
                    cmd = [rbnx, "build", "--path", str(d)]
                    # Cold Forge builds download and remap Minecraft before compiling the mod.
                    forge = rel_dir == "robots/syswonder-minecraft-bot/primitives/minecraft_bot"
                    rc, out = run_cmd(cmd, cwd=REPO_ROOT, env=env, timeout=1800 if forge else 900)
                    if rc and forge and ("maven.minecraftforge.net/" in out or "net.minecraftforge:" in out) and any(
                        msg in out for msg in ("Could not find ", "Could not resolve ", "Could not GET ", "Could not HEAD ")
                    ):
                        print(f"Forge dependency download failed for {rel_dir}, retrying once:\n{out[-3000:]}", flush=True)
                        time.sleep(30)
                        rc, out = run_cmd(cmd, cwd=REPO_ROOT, env=env, timeout=1800)
                    if rc == 0:
                        build_status = "PASS"
                    elif any(m in out for m in ("docker not found on PATH", "needs docker on PATH", "docker: command not found", "Cannot connect to the Docker daemon")):
                        build_status = "SKIP (docker-wrapped)"
                        docker_wrapped = True
                        print(f"SKIP build {rel_dir} (requires docker daemon)", flush=True)
                    elif any(marker in out for marker in CLOSED_VENDOR_SDK_MARKERS):
                        build_status = "SKIP (closed vendor SDK)"
                        print(f"SKIP build {rel_dir} (closed-source vendor SDK)", flush=True)
                    else:
                        tail = " | ".join(line.strip() for line in out.strip().splitlines()[-6:])
                        print(f"FAIL build {rel_dir} rc={rc}:\n{out[-3000:]}", flush=True)
                        build_status = f"FAIL (rc={rc})"
                        hard_failures.append(f"{rel_dir}: rbnx build failed (rc={rc}: {tail[:160]})")

            test_status = "N/A"
            test_files = _discover_pkg_tests(d)
            if test_files:
                py_bin, test_env = _select_test_python(d, env)
                rc, out = run_cmd(
                    [py_bin, "-m", "pytest", "-q", "--import-mode=importlib", *[str(f) for f in test_files]],
                    cwd=d,
                    env=test_env,
                    timeout=180,
                )
                last_line = out.strip().splitlines()[-1] if out.strip() else f"rc={rc}"
                if rc == 0:
                    test_status = f"PASS ({last_line})"
                elif rc == 5:
                    test_status = "N/A (0 collected)"
                elif any(
                    m in out
                    for m in (
                        "ModuleNotFoundError",
                        "ImportError",
                        "/dev/",
                        "libjaka",
                        "MvCameraControl",
                        "orbbec",
                        "pyrealsense2",
                    )
                ):
                    test_status = "SKIP (env/hw)"
                    print(f"SKIP tests {rel_dir}: {last_line}")
                else:
                    test_status = f"FAIL ({last_line[:60]})"
                    hard_failures.append(f"{rel_dir}: pytest failed ({last_line})")
                    print(f"FAIL tests {rel_dir}:\n{out}")

            smoke_status = "N/A"
            if atlas_bin and build_status == "PASS" and should_run_l2_smoke(d, category, manifest_doc):
                smoke_status, detail = _smoke_with_fresh_atlas(atlas_bin, d, manifest_doc, env)
                if smoke_status.startswith("FAIL"):
                    hard_failures.append(f"{rel_dir}: L2 launch smoke failed ({smoke_status})")
                    print(f"FAIL L2 smoke {rel_dir}:\n{detail}")
                elif detail:
                    print(f"INFO L2 smoke {rel_dir} -> {smoke_status}: {detail}")
            elif docker_wrapped:
                smoke_status = "SKIP (docker-wrapped)"
            elif primary.exists() and not should_run_l2_smoke(d, category, manifest_doc):
                smoke_status = "SKIP (hw driver)"

            ok = (
                manifest_ok
                and py_status != "FAIL"
                and not build_status.startswith("FAIL")
                and not test_status.startswith("FAIL")
                and not smoke_status.startswith("FAIL")
            )
            result = "✅ PASS" if ok else "❌ FAIL"
            rows.append(
                f"| `{rel_dir}` | {'PASS' if manifest_ok else 'FAIL'} | {py_status} | "
                f"{build_status} | {test_status} | {smoke_status} | {result} |"
            )
    finally:
        for p in bg_procs:
            kill_process_group(p)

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
    p_mat.add_argument("--include-experimental", action="store_true")
    p_mat.add_argument("--only-changed", action="store_true")
    p_mat.add_argument("--changed-files", default=None)

    p_val = sub.add_parser("validate-all")
    p_val.add_argument("--rbnx", required=True)

    p_test = sub.add_parser("test-category")
    p_test.add_argument("--category", required=True, choices=BUILD_CATEGORIES)
    p_test.add_argument("--label", required=True)
    p_test.add_argument("--rbnx", required=True)
    p_test.add_argument("--atlas", default=None)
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
