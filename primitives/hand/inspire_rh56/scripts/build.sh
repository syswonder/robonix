#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Inspire RH56 primitive build phase.
#
# Robonix package convention: every Python package gets a uv-managed venv under
# rbnx-build/. Build installs the Python deps (robocix-api runtime deps +
# pyserial), runs rbnx codegen so the hand gRPC stubs (hand_pb2,
# hand_pb2_grpc, robonix_contracts_pb2_grpc) are generated under
# rbnx-build/codegen/, and verifies the generated imports.
set -euo pipefail
# Use TUNA mirror for uv/pip when on a domestic (CN) network. Override via env.
: "${UV_INDEX_URL:=https://pypi.tuna.tsinghua.edu.cn/simple}"
: "${PIP_INDEX_URL:=https://pypi.tuna.tsinghua.edu.cn/simple}"
export UV_INDEX_URL PIP_INDEX_URL
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

BUILD="rbnx-build"
VENV="$BUILD/venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    echo "[inspire_hand/build] clean: removing $BUILD"
    rm -rf "$BUILD"
fi

if ! command -v uv >/dev/null 2>&1; then
    echo "[inspire_hand/build] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/" >&2
    exit 1
fi
[[ -d "$VENV" ]] || uv venv "$VENV"

# Install runtime + codegen deps only when the marker is missing (idempotent
# builds; the versions mirror pylib/robonix-api/pyproject.toml).
if [[ ! -f "$BUILD/.deps-installed" ]]; then
    echo "[inspire_hand/build] uv pip install deps → $VENV"
    uv pip install --python "$VENV/bin/python" \
        "grpcio==1.80.0" \
        "grpcio-tools==1.76.0" \
        "protobuf==6.33.6" \
        "mcp>=1.27,<2" \
        "fastmcp>=3,<5" \
        "pyyaml>=6" \
        "pyserial>=3.5"
    touch "$BUILD/.deps-installed"
fi

echo "[inspire_hand/build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$PKG/$VENV/bin/python" \
    PATH="$PKG/$VENV/bin:$PATH" \
    rbnx codegen --mcp -p "$PKG"

# Verify generated stubs import cleanly so a missing PYTHONPATH cannot degrade
# into a registration timeout at rbnx boot.
CODEGEN_PYTHONPATH="$PKG/$BUILD/codegen/proto_gen:$PKG/$BUILD/codegen/robonix_mcp_types"
ROBONIX_API="$(rbnx path robonix-api)"
PYTHONPATH="$CODEGEN_PYTHONPATH:$ROBONIX_API:${PYTHONPATH:-}" "$VENV/bin/python" - <<'PY'
import hand_pb2
import robonix_contracts_pb2
import robonix_contracts_pb2_grpc
import serial
import robonix_api

print("[inspire_hand/build] generated gRPC imports + pyserial OK")
PY

echo "[inspire_hand/build] done."
