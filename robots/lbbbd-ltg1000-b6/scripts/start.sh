#!/usr/bin/env bash
# Startup entry: read VLM key -> start rbnx boot.
#
# Usage:
#   bash scripts/start.sh [manifest]   # defaults to robonix_manifest.local.yaml,
#                                      # falling back to robonix_manifest.yaml
#
# This machine has no ROS 2 graph (upper services call primitives through gRPC / MCP
# registered with Atlas; power_* goes only over MCP; the primitive connects directly to
# the PLC over TCP inside the process), so
# no setup.bash is sourced and no rmw_zenohd is started -- the only "external process"
# is the PLC itself.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REPO_ROOT="$(cd "$DEPLOY_DIR/../.." && pwd -P)"
# The primitive is referenced through ${ROBONIX_SOURCE_PATH}; default it to this
# repo root (the registered rbnx source path may point at another checkout).
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$REPO_ROOT}"

# The build-time .venv handles two things:
#   1. The codegen interpreter. protobuf is pinned to 6.33.6 at build time; generating
#      *_pb2 with system python3 (possibly older or newer protoc) makes the primitive fail
#      at import with "Runtime version cannot be older than the linked gencode version".
#      If rbnx boot triggers a build inline, the child inherits this variable.
#   2. mcp / fastmcp / uvicorn needed at runtime import (see package README: after MCP is
#      declared, `_ensure_mcp_app` looks for them at import time). System python3 may not
#      have them, so put .venv/bin first in PATH: bare `python3` in child processes uses the
#      venv one; the venv is created with --system-site-packages, so other system packages
#      remain visible.
# No error if .venv is absent -- offline debugging without MCP still works; missing packages
# are reported clearly as ImportError in the startup log. Just run scripts/build.sh once first.
if [[ -x "$DEPLOY_DIR/.venv/bin/python" ]]; then
  export RBNX_CODEGEN_PYTHON="${RBNX_CODEGEN_PYTHON:-$DEPLOY_DIR/.venv/bin/python}"
  export PATH="$DEPLOY_DIR/.venv/bin:$PATH"
else
  echo "[start] Missing $DEPLOY_DIR/.venv -- run bash scripts/build.sh first" >&2
  echo "        If mcp / fastmcp are missing at runtime, the stack fails when importing the primitive." >&2
fi

# Local first: if the gitignored robonix_manifest.local.yaml exists (temporarily pointing a
# package at a neighboring checkout), use it; otherwise use the committed manifest.
DEFAULT_MANIFEST="$DEPLOY_DIR/robonix_manifest.local.yaml"
[[ -f "$DEFAULT_MANIFEST" ]] || DEFAULT_MANIFEST="$DEPLOY_DIR/robonix_manifest.yaml"
MANIFEST="${1:-$DEFAULT_MANIFEST}"
if [[ ! -f "$MANIFEST" ]]; then
  echo "[start] Manifest not found: $MANIFEST" >&2
  exit 1
fi

# The pilot's three ${VLM_*} variables are expanded from the boot process's environment.
# Keeping a gitignored .vlmkey (containing the three lines export VLM_BASE_URL=... etc.)
# is better than leaving the key in history.
if [[ -f "$DEPLOY_DIR/.vlmkey" ]]; then
  # shellcheck disable=SC1091
  source "$DEPLOY_DIR/.vlmkey"
fi
missing=()
[[ -n "${VLM_BASE_URL:-}" ]] || missing+=("VLM_BASE_URL")
[[ -n "${VLM_API_KEY:-}"  ]] || missing+=("VLM_API_KEY")
[[ -n "${VLM_MODEL:-}"    ]] || missing+=("VLM_MODEL")
if (( ${#missing[@]} > 0 )); then
  echo "[start] ${missing[*]} not set; pilot will fail to start." >&2
  echo "        Template at $DEPLOY_DIR/.vlmkey.example:" >&2
  echo "          cp .vlmkey.example .vlmkey && chmod 600 .vlmkey" >&2
  echo "        Then fill in the three values (.vlmkey is already gitignored)." >&2
  echo "        To run the offline chain only, use a fake VLM as described at the end of the template." >&2
fi

cd "$DEPLOY_DIR"
mkdir -p rbnx-boot/logs

rbnx boot -v -f "$MANIFEST"
