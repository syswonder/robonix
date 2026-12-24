#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# lynx_lidar runtime — sources ROS and the rslidar workspace, installs the
# driver if it is missing, then runs the primitive. Driver and static TF
# processes are spawned and reaped by lynx_lidar.main through SpawnRegistry.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
RSLIDAR_WS="${RSLIDAR_WS:-$HOME/rslidar_ws}"
set +u
source "${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"

RSLIDAR_NODE="$RSLIDAR_WS/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node"
if [ ! -x "$RSLIDAR_NODE" ] && [ "${LYNX_LIDAR_AUTO_INSTALL:-1}" != "0" ]; then
  echo "[lynx_lidar] rslidar driver missing at $RSLIDAR_NODE; running scripts/install.sh" >&2
  RSLIDAR_WS="$RSLIDAR_WS" bash "$PKG/scripts/install.sh"
fi

if [ -f "$RSLIDAR_WS/install/setup.bash" ]; then
  source "$RSLIDAR_WS/install/setup.bash"
fi
set -u
export PYTHONPATH="$(rbnx path robonix-api):$PKG:${PYTHONPATH:-}"
exec "${LYNX_PYTHON:-python3}" -m lynx_lidar.main
