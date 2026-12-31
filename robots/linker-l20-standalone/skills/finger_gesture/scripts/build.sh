#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# finger_gesture skill build phase.
#
# Self-contained: creates a uv-managed venv under rbnx-build/, installs the
# robonix skill runtime deps (grpcio / mcp / fastmcp), runs rbnx codegen --mcp
# so the lifecycle gRPC stubs and the typed MCP Request/Response classes
# (finger_gesture_mcp) are generated under rbnx-build/codegen/, and verifies
# the generated imports.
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
    echo "[finger_gesture/build] clean: removing $BUILD"
    rm -rf "$BUILD"
fi

if ! command -v uv >/dev/null 2>&1; then
    echo "[finger_gesture/build] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/" >&2
    exit 1
fi
[[ -d "$VENV" ]] || uv venv "$VENV"

ROBONIX_API="$(rbnx path robonix-api)"

# Install runtime + codegen deps only when the marker is missing (idempotent
# builds). Versions mirror pylib/robonix-api/pyproject.toml.
if [[ ! -f "$BUILD/.deps-installed" ]] || ! "$VENV/bin/python" -c \
    "import robonix_api._grpc_server, grpc, mcp, fastmcp, uvicorn" >/dev/null 2>&1; then
    echo "[finger_gesture/build] uv pip install deps → $VENV"
    uv pip install --python "$VENV/bin/python" \
        "$ROBONIX_API" \
        "grpcio==1.80.0" \
        "grpcio-tools==1.76.0" \
        "protobuf==6.33.6" \
        "mcp>=1.27,<2" \
        "fastmcp>=3,<5" \
        "uvicorn>=0.30"
    touch "$BUILD/.deps-installed"
fi

echo "[finger_gesture/build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$PKG/$VENV/bin/python" \
    PATH="$PKG/$VENV/bin:$PATH" \
    rbnx codegen --mcp -p "$PKG"

# Verify generated stubs import cleanly so a missing PYTHONPATH cannot degrade
# into a registration timeout at rbnx boot.
CODEGEN_PYTHONPATH="$PKG/$BUILD/codegen/proto_gen:$PKG/$BUILD/codegen/robonix_mcp_types"
PYTHONPATH="$CODEGEN_PYTHONPATH:$ROBONIX_API:$PKG:${PYTHONPATH:-}" "$VENV/bin/python" - <<'PY'
import robonix_contracts_pb2  # noqa: F401
import robonix_contracts_pb2_grpc  # noqa: F401
import robonix_api
import hand_pb2
import hand_pb2_grpc  # noqa: F401
from finger_gesture_mcp import (
    CountToFive_Request,
    CountToFive_Response,
    FingerDance_Request,
    FingerDance_Response,
    ShowGesture_Request,
    ShowGesture_Response,
)
import finger_gesture.main  # noqa: F401

print("[finger_gesture/build] generated gRPC + MCP imports OK:", ShowGesture_Request.__name__, ShowGesture_Response.__name__, CountToFive_Request.__name__, CountToFive_Response.__name__, FingerDance_Request.__name__, FingerDance_Response.__name__)
PY

echo "[finger_gesture/build] done."
