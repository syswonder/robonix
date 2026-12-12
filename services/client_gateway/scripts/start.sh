#!/usr/bin/env bash
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
VENV="$PKG/rbnx-build/runtime-venv"

if [[ ! -x "$VENV/bin/python" ]]; then
    echo "[client-gateway/start] error: build the package before starting it" >&2
    exit 1
fi

"$VENV/bin/python" -c "import rclpy, tf2_ros" || {
    echo "[client-gateway/start] error: source the deployment ROS 2 setup and build with its Python interpreter" >&2
    exit 1
}

export PYTHONPATH="$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
exec "$VENV/bin/python" -m client_gateway.main "$@"
