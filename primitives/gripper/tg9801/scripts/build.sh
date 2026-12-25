#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
ROS_SETUP="${RBNX_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"

# Package-local venv with system site-packages so rclpy from the system ROS 2
# installation is visible. robonix_api itself is loaded from the Robonix
# source tree at start time via `rbnx path robonix-api`.
VENV="$PKG/.venv"
if [[ ! -x "$VENV/bin/python" ]]; then
  python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/pip" install -q -r "$PKG/requirements.txt"

# Generate gRPC/MCP/ROS 2 code with the package venv interpreter, then build
# the ROS 2 message overlay that start.sh sources.
# ROS setup.bash references unset variables under `set -u`; relax it around
# the source calls.
set +u
source "$ROS_SETUP"
set -u
rbnx codegen -p "$PKG" --mcp --ros2 --python "$VENV/bin/python"
cd "$PKG/rbnx-build/codegen/ros2_idl"
colcon build --packages-up-to gripper

echo "[jaka_gripper] build done"
