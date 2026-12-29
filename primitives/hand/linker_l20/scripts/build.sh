#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build phase: self-contained uv venv under rbnx-build/, runtime + codegen
# deps, rbnx codegen for the global hand contracts, then an import smoke check.
set -euo pipefail
: "${UV_INDEX_URL:=https://pypi.tuna.tsinghua.edu.cn/simple}"
: "${PIP_INDEX_URL:=https://pypi.tuna.tsinghua.edu.cn/simple}"
export UV_INDEX_URL PIP_INDEX_URL
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

BUILD="rbnx-build"
VENV="$BUILD/venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    echo "[linker_l20/build] clean: removing $BUILD"
    rm -rf "$BUILD"
fi

if ! command -v uv >/dev/null 2>&1; then
    echo "[linker_l20/build] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/" >&2
    exit 1
fi
[[ -d "$VENV" ]] || uv venv "$VENV"

ROBONIX_API="$(rbnx path robonix-api)"

if [[ ! -f "$BUILD/.deps-installed" ]] || ! "$VENV/bin/python" -c \
    "import robonix_api._grpc_server, linkerbot_hand, linkerbot_transport.can, yaml" >/dev/null 2>&1; then
    echo "[linker_l20/build] uv pip install deps → $VENV"
    uv pip install --python "$VENV/bin/python" \
        "$ROBONIX_API" \
        "grpcio==1.80.0" \
        "grpcio-tools==1.76.0" \
        "protobuf==6.33.6" \
        "pyyaml>=6" \
        "linkerbot-hand>=2.0.0,<3"
    touch "$BUILD/.deps-installed"
fi

echo "[linker_l20/build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$PKG/$VENV/bin/python" \
    PATH="$PKG/$VENV/bin:$PATH" \
    rbnx codegen --mcp -p "$PKG"

CODEGEN_PYTHONPATH="$PKG/$BUILD/codegen/proto_gen:$PKG/$BUILD/codegen/robonix_mcp_types"
PYTHONPATH="$CODEGEN_PYTHONPATH:$ROBONIX_API:$PKG:${PYTHONPATH:-}" \
    "$VENV/bin/python" - <<'PY'
import linkerbot_hand
from linkerbot_transport.can import CANTransport  # noqa: F401
import robonix_api
import robonix_api._grpc_server
import robonix_contracts_pb2  # noqa: F401
import robonix_contracts_pb2_grpc  # noqa: F401
import hand_pb2
import hand_pb2_grpc  # noqa: F401
import linker_l20.main  # noqa: F401
print("[linker_l20/build] runtime + generated gRPC imports OK")
PY

echo "[linker_l20/build] done"
