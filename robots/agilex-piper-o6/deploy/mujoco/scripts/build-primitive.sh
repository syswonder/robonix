#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Primitive codegen: run rbnx codegen on the host (grpcio-tools is installed in the repo venv).
# Reference: reference/scripts/build-primitive.sh
set -euo pipefail
PKG_REL="${1:?package path required}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PKG="${RBNX_PACKAGE_ROOT:-$ROOT/$PKG_REL}"

VENV="$ROOT/.venv"                          # repository root .venv
# rbnx generates the Python stubs using the python3 on PATH (RBNX_CODEGEN_PYTHON does not
# take effect in some versions), so put an interpreter with grpcio-tools first on PATH.
# Local (no Docker) adaptation: .venv only installs the runtime dependencies from pyproject
# (uv sync does not include grpcio-tools), so it cannot be preferred unconditionally; as in
# the root build.sh, pick an interpreter that can actually import grpc_tools.
CODEGEN_PY=""
for py in "$VENV/bin/python" "$HOME/.robonix/codegen-venv/bin/python" "$HOME/miniconda3/bin/python3" "$(command -v python3 2>/dev/null || true)" /usr/bin/python3; do
    [[ -n "$py" && -x "$py" ]] || continue
    if "$py" -c 'import grpc_tools' >/dev/null 2>&1; then CODEGEN_PY="$py"; break; fi
done
if [[ -n "$CODEGEN_PY" ]]; then
    export PATH="$(dirname "$CODEGEN_PY"):$PATH"
    export RBNX_CODEGEN_PYTHON="$CODEGEN_PY"
    echo "[build] codegen python: $CODEGEN_PY"
else
    echo "[build] WARNING: no python3 with grpcio-tools found" >&2
fi
rbnx codegen -p "$PKG" --mcp
