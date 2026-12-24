#!/usr/bin/env bash
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
rbnx validate "$PKG"
PY="${LOCALIZATION_PYTHON:-/usr/bin/python3}"
set +u
source "${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
set -u
rbnx codegen -p "$PKG" --ros2 --python "$PY"
(
    cd "$PKG/rbnx-build/codegen/ros2_idl"
    colcon build --packages-select gnss \
        --cmake-args "-DPython3_EXECUTABLE=$PY" "-DPYTHON_EXECUTABLE=$PY"
)
mkdir -p "$PKG/rbnx-build"
touch "$PKG/rbnx-build/.rbnx-built"
