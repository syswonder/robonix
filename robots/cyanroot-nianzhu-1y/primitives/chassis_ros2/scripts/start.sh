#!/usr/bin/env bash
# Start phase: serve the provider from the venv prepared by scripts/build.sh.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
if [[ -f rbnx-build/vendor_ws/install/setup.bash ]]; then
    set +u
    source rbnx-build/vendor_ws/install/setup.bash
    set -u
fi
CODEGEN="$PKG/rbnx-build/codegen"
export PYTHONPATH="$CODEGEN/proto_gen:$CODEGEN/robonix_mcp_types:${PYTHONPATH:-}"
exec rbnx-build/venv/bin/python -m slamware_ros2_chassis.provider
