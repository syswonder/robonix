#!/usr/bin/env bash
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
set +u
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "$PKG/rbnx-build/codegen/ros2_idl/install/setup.bash"
set -u
export PYTHONPATH="${ELITE_CS_SDK_PYTHON:+$ELITE_CS_SDK_PYTHON:}$(rbnx path robonix-api):$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
exec python3 -m elite_arm.main
