#!/usr/bin/env bash
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
PYTHON="$PKG/rbnx-build/venv/bin/python"
if [[ ! -x "$PYTHON" ]]; then
  uv venv --python 3.11 "$PKG/rbnx-build/venv"
fi
uv pip install --python "$PYTHON" -r "$PKG/requirements.txt" "$(rbnx path robonix-api)"
RBNX_CODEGEN_PYTHON="$PYTHON" rbnx codegen -p "$PKG" --mcp
# Use the SDK's types once it supplies the operation; otherwise build the bundled client.
if ! grep -q 'message GetGripperState_Response' "$PKG/rbnx-build/proto-staging/gripper.proto" 2>/dev/null; then
  "$PYTHON" -m grpc_tools.protoc -I "$PKG/client" -I "$PKG/rbnx-build/proto-staging" \
    --python_out="$PKG/rbnx-build/codegen/proto_gen" "$PKG/client/gripper.proto"
fi
