#!/usr/bin/env bash
# Build phase: venv, robonix-api, vendor message types and Robonix codegen,
# all under rbnx-build/. Runtime (scripts/start.sh) only activates and serves.
#
# Environment:
#   RBNX_BUILD_CLEAN=1   remove rbnx-build/ first
#   ROBONIX_API_PATH     robonix-api source (default: `rbnx path robonix-api`)
#   SLAMWARE_ROS2_SDK    vendor ROS 2 SDK archive or directory, used when the
#                        vendor's slamware_ros_sdk types are not already sourced
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
VENV="rbnx-build/venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    rm -rf rbnx-build
fi
mkdir -p rbnx-build

# Vendor message and service types: use an existing vendor workspace when one
# is sourced, otherwise generate them from the SDK given in SLAMWARE_ROS2_SDK.
if ! python3 -c "import slamware_ros_sdk.msg" 2>/dev/null; then
    bash scripts/build_vendor_interfaces.sh
    set +u
    source rbnx-build/vendor_ws/install/setup.bash
    set -u
fi

# System site packages expose rclpy and the ROS 2 message types.
if [[ ! -d "$VENV" ]]; then
    python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/python" -m pip install --quiet --upgrade pip

# robonix-api must match the Atlas it registers with: prefer the copy in the
# local Robonix source tree; the PyPI release predates the shared lifecycle.
API_SRC="${ROBONIX_API_PATH:-$(rbnx path robonix-api 2>/dev/null || true)}"
if [[ -n "$API_SRC" && -f "$API_SRC/pyproject.toml" ]]; then
    # Install from a copy: building in place would write into the Robonix tree.
    echo "[build] robonix-api from $API_SRC (installed from a copy)"
    rm -rf rbnx-build/robonix-api-src
    mkdir -p rbnx-build/robonix-api-src
    tar -C "$API_SRC" --exclude=build --exclude='*.egg-info' --exclude=__pycache__ -cf - . \
        | tar -C rbnx-build/robonix-api-src -xf -
    "$VENV/bin/python" -m pip install --quiet "rbnx-build/robonix-api-src[codegen]"
else
    echo "[build] warning: no Robonix source tree; robonix-api from PyPI may not match Atlas" >&2
    "$VENV/bin/python" -m pip install --quiet "robonix-api[codegen]"
fi

echo "[build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$PKG/$VENV/bin/python" PATH="$PKG/$VENV/bin:$PATH" \
    rbnx codegen -p "$PKG" --mcp

# Every contract in the table must resolve to a generated reply class.
CODEGEN="$PKG/rbnx-build/codegen"
PYTHONPATH="$CODEGEN/proto_gen:$CODEGEN/robonix_mcp_types:$PKG:${PYTHONPATH:-}" "$VENV/bin/python" - <<'PY'
import importlib

import robonix_contracts_pb2_grpc  # noqa: F401
from slamware_ros2_chassis import contracts

idls = [rpc.idl for rpc in contracts.RPC.values()] + [contracts.HEALTH_STREAM_IDL]
for idl in idls:
    package, _, name = idl.split("/")
    getattr(importlib.import_module(f"{package}_pb2"), name[:-len(".srv")] + "_Response")
mcp = importlib.import_module("chassis_mcp")
mcp.ExecuteMoveCommand_Request, mcp.ExecuteMoveCommand_Response
import slamware_ros_sdk.msg, slamware_ros_sdk.srv  # noqa: E401,F401
print(f"[build] stubs OK: {len(idls)} reply classes, move MCP types, vendor types")
PY
echo "[build] done"
