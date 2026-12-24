#!/usr/bin/env bash
# Start phase: run the primitive with its package-local venv.
set -eo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

CODEGEN_PROTO="$PKG_ROOT/rbnx-build/codegen/proto_gen"
CODEGEN_MCP="$PKG_ROOT/rbnx-build/codegen/robonix_mcp_types"
if [[ ! -d "$CODEGEN_PROTO" || ! -d "$CODEGEN_MCP" ]]; then
  echo "[hdu_cass_plc/start] missing codegen output ($PKG_ROOT/rbnx-build/codegen) — run bash scripts/build.sh" >&2
  exit 2
fi

PY="$PKG_ROOT/.venv/bin/python"
if [[ ! -x "$PY" ]]; then
  echo "[hdu_cass_plc/start] missing $PY — run bash scripts/build.sh" >&2
  exit 2
fi

export PYTHONPATH="$CODEGEN_PROTO:$CODEGEN_MCP:$PKG_ROOT:$(rbnx path robonix-api 2>/dev/null || true):${PYTHONPATH:-}"
exec "$PY" -u -m hdu_cass_plc.main
