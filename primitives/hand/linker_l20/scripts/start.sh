#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Start the LinkerHand L20 hand primitive from the build.sh venv.
set -euo pipefail
echo "[linker_l20] starting..."

PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

PY="$PKG_ROOT/rbnx-build/venv/bin/python"
if [[ ! -x "$PY" ]]; then
    PY="${LINKER_L20_PYTHON:-$(command -v python3)}"
fi

ROBONIX_API="$(rbnx path robonix-api)"
export PYTHONPATH="$ROBONIX_API:$PKG_ROOT:$PKG_ROOT/rbnx-build/codegen/proto_gen:$PKG_ROOT/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"

exec "$PY" -m linker_l20.main
