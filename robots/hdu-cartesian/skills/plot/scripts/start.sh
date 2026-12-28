#!/usr/bin/env bash
# Start phase: exec the native Python plotting skill process with its package venv.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

CODEGEN_PROTO="$PKG/rbnx-build/codegen/proto_gen"
CODEGEN_MCP="$PKG/rbnx-build/codegen/robonix_mcp_types"
if [[ ! -d "$CODEGEN_PROTO" || ! -d "$CODEGEN_MCP" ]]; then
    echo "[plot/start] codegen output missing — run scripts/build.sh" >&2
    exit 2
fi

PY="$PKG/.venv/bin/python"
if [[ ! -x "$PY" ]]; then
    echo "[plot/start] missing $PY — run bash scripts/build.sh" >&2
    exit 2
fi

export PYTHONPATH="$CODEGEN_PROTO:$CODEGEN_MCP:$PKG:$(rbnx path robonix-api 2>/dev/null || true):${PYTHONPATH:-}"
exec "$PY" -u -m plot.main
