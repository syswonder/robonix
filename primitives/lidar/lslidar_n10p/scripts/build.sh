#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"

rbnx codegen -p "$PKG" --ros2

set +u
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
set -u

( cd "$PKG/rbnx-build/codegen/ros2_idl" && colcon build --packages-up-to lidar )

echo "[n10p_lslidar] build done"
