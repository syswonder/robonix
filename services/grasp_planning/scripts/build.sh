#!/usr/bin/env bash
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
PYTHON="$PKG/rbnx-build/venv/bin/python"
if [[ ! -x "$PYTHON" ]]; then
  uv venv --python 3.11 "$PKG/rbnx-build/venv"
fi
uv pip install --python "$PYTHON" -r "$PKG/requirements.txt" "$(rbnx path robonix-api)"
RBNX_CODEGEN_PYTHON="$PYTHON" rbnx codegen -p "$PKG" --mcp
