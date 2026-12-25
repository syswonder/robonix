#!/usr/bin/env bash
# Deployment build entry: prepares the deployment-local venv (robonix_api deps
# + grpcio-tools for package codegen, with --system-site-packages so rclpy from
# the system ROS 2 install is visible), then builds the selected manifest.
# The system python3 is left untouched: JetPack pins an older grpcio than the
# generated bindings need.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$DEPLOY_DIR/../.." && pwd -P)"
# Main-repo packages are referenced through ${ROBONIX_SOURCE_PATH}; default it
# to this repository root so the deployment works without sibling checkouts.
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$REPO_ROOT}"
VENV="$DEPLOY_DIR/.venv"

if [[ ! -x "$VENV/bin/python" ]]; then
    python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/pip" install -q --disable-pip-version-check \
    grpcio==1.80.0 protobuf==6.33.6 "mcp>=1.27,<2" "fastmcp>=3,<5" \
    "pyyaml>=6" "requests>=2.25" grpcio-tools==1.76.0

# rbnx codegen inside fetched packages honours this interpreter override.
export RBNX_CODEGEN_PYTHON="$VENV/bin/python"
export PATH="$VENV/bin:$PATH"

# primitive/mid360_lidar's CMake only searches /usr/local for the Livox SDK;
# this host's SDK was built into ~/livox_ws/install.
export CMAKE_PREFIX_PATH="$HOME/livox_ws/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

# The Robonix workspace uv.lock is locked to the Tsinghua index; without this
# a host uv.toml pointing at another mirror makes `uv sync --locked` fail.
export UV_DEFAULT_INDEX="https://pypi.tuna.tsinghua.edu.cn/simple"

# Build from the main repo root so the manifest path is repo-relative; rbnx
# resolves package paths and rbnx-boot/ relative to the manifest's own
# directory. Prefer the gitignored local override (site secrets) when present.
cd "$REPO_ROOT"
MANIFEST="robots/jaka-lumi-tg9801/robonix_manifest.local.yaml"
[[ -f "$MANIFEST" ]] || MANIFEST="robots/jaka-lumi-tg9801/robonix_manifest.yaml"

rbnx build --no-update-check -f "$MANIFEST"
