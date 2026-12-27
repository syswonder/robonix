#!/usr/bin/env bash
set -eo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
PYTHON="${RBNX_CODEGEN_PYTHON:-python3}"
uv pip install --python "$PYTHON" -r "$PKG/requirements.txt"

mkdir -p rbnx-build/data
rbnx codegen -p "$PKG"
rbnx codegen -p "$PKG" --mcp
echo "[roboarm_grasp] build done"
