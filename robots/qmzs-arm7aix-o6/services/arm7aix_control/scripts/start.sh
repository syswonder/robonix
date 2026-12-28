#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Start arm7aix_control: register with atlas, declare MCP tools, and lazily
# initialize rclpy topic I/O.
set -eo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

# Pick up the ROS 2 environment even when `rbnx boot` is invoked directly
# (without going through the deployment start.sh).
if [[ -z "${ROS_DISTRO:-}" && -f /opt/ros/humble/setup.bash ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  set -u
fi

export PYTHONPATH="$(rbnx path robonix-api):$PKG_ROOT:${PYTHONPATH:-}"
# In the deployment RBNX_PYTHON points at .venv/bin/python (--system-site-packages,
# includes rclpy/mcp).
PY="${RBNX_PYTHON:-python3}"
exec "$PY" -m arm7aix_control.main
