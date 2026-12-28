#!/usr/bin/env bash
# Deployment build entry: prepares a deployment-local venv (robonix_api deps
# + grpcio-tools for package codegen, with --system-site-packages so rclpy
# from the system ROS 2 install is visible), then builds the selected
# manifests. Keeps the system python3 untouched (JetPack tensorflow pins
# protobuf<5; robonix_api needs protobuf 6).
set -euo pipefail
DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$DEPLOY_DIR/../.." && pwd -P)"
# The migrated primitives (jaka_arm, jaka_gripper) and the in-tree services
# are referenced through ${ROBONIX_SOURCE_PATH}; default it to this repo root.
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$REPO_ROOT}"
VENV="$DEPLOY_DIR/.venv"

if [[ ! -x "$VENV/bin/python" ]]; then
  python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/pip" install -q \
  grpcio==1.80.0 protobuf==6.33.6 "mcp>=1.27,<2" "fastmcp>=3,<5" "pyyaml>=6" \
  grpcio-tools==1.76.0

# rbnx codegen inside fetched packages honors this interpreter override.
export RBNX_CODEGEN_PYTHON="$VENV/bin/python"
export PATH="$VENV/bin:$PATH"

# Build from the main repo root so the manifest path is repo-relative; rbnx
# resolves package paths and rbnx-boot/ relative to the manifest's own
# directory (robots/jaka-mini-tg9801/). --no-update-check keeps the url
# entries (robot_description, camera, services, pick stack) from probing
# GitHub; refresh them with `rbnx update`.
cd "$REPO_ROOT"
MANIFEST="robots/jaka-mini-tg9801/robonix_manifest.yaml"
rbnx build --no-update-check -f "$MANIFEST"
