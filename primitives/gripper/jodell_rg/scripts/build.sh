#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -eo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
FLAGS=(--ros2)
[[ "${RBNX_BUILD_CLEAN:-}" == "1" ]] && FLAGS+=(--clean)
# proto_gen for the gRPC contracts; ros2_idl for gripper/msg/GripperState,
# which no stock ROS 2 package provides.
rbnx codegen -p "$PKG" "${FLAGS[@]}"
source "${RBNX_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
set -u
cd "$PKG/rbnx-build/codegen/ros2_idl"
HOME="${HOME:-/tmp}" colcon build --packages-select gripper
python3 -m compileall -q "$PKG/jodell_gripper"
