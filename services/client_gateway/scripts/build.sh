#!/usr/bin/env bash
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
VENV="$PKG/rbnx-build/runtime-venv"
PYTHON_BIN="${ROBONIX_GATEWAY_PYTHON:-$(command -v python3)}"

if ! command -v uv >/dev/null 2>&1; then
    echo "[client-gateway/build] error: 'uv' not found on PATH" >&2
    exit 1
fi
if ! command -v rbnx >/dev/null 2>&1; then
    echo "[client-gateway/build] error: 'rbnx' not found on PATH" >&2
    exit 1
fi
if [[ ! -x "$PYTHON_BIN" ]]; then
    echo "[client-gateway/build] error: Python interpreter is not executable: $PYTHON_BIN" >&2
    exit 1
fi

cd "$PKG"
mkdir -p "$PKG/rbnx-build"
uv venv --python "$PYTHON_BIN" --system-site-packages --allow-existing "$VENV"
VIRTUAL_ENV="$VENV" uv sync --locked --active --no-managed-python

# Codegen is driven by the active Robonix CLI so its pinned protobuf toolchain
# remains independent of the ROS 2 packages supplied by the deployment.
PATH="$VENV/bin:$PATH" rbnx codegen --mcp -p "$PKG"

PYTHONPATH="$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}" \
    "$VENV/bin/python" - <<'PY'
import fastapi
import uvicorn
import client_gateway.app
import client_gateway.capabilities

print("[client-gateway/build] Gateway imports OK")
PY
