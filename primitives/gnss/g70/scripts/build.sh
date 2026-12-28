#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
rbnx validate "$PKG"
PY="${G70_PYTHON:-/usr/bin/python3}"
set +u
if [[ -n "${ROS_SETUP:-}" ]]; then
    source "$ROS_SETUP"
elif [[ -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]]; then
    source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
elif [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
    echo "Source a ROS 2 environment or set ROS_SETUP to its setup.bash" >&2
    exit 1
fi
set -u
rbnx codegen -p "$PKG" --ros2
(
    cd "$PKG/rbnx-build/codegen/ros2_idl"
    colcon build --packages-select gnss \
        --cmake-args "-DPython3_EXECUTABLE=$PY" "-DPYTHON_EXECUTABLE=$PY"
)
mkdir -p "$PKG/rbnx-build/data"
touch "$PKG/rbnx-build/.rbnx-built"
