#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build phase: fetch/use pinned IntelRealSense/realsense-ros, colcon-build
# realsense2_camera, then run rbnx codegen.
#
# Set REALSENSE_ROS_SRC to a pre-cloned checkout if building offline.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
CLEAN="${RBNX_BUILD_CLEAN:-}"
REALSENSE_REV="960306819f45006ca3f903aa046bed32c509679a"

if [[ "$CLEAN" == "1" ]]; then
    echo "[realsense_camera/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi
mkdir -p rbnx-build/ws/src rbnx-build/data

if [[ -n "${REALSENSE_ROS_SRC:-}" ]]; then
    ln -snf "$REALSENSE_ROS_SRC" "$PKG/rbnx-build/ws/src/realsense-ros"
elif [[ ! -d "$PKG/rbnx-build/ws/src/realsense-ros" ]]; then
    echo "[realsense_camera/build] fetching IntelRealSense/realsense-ros @ ${REALSENSE_REV:0:12}"
    git init "$PKG/rbnx-build/ws/src/realsense-ros"
    git -C "$PKG/rbnx-build/ws/src/realsense-ros" remote add origin "https://github.com/IntelRealSense/realsense-ros.git"
    git -C "$PKG/rbnx-build/ws/src/realsense-ros" fetch --depth 1 origin "$REALSENSE_REV"
    git -C "$PKG/rbnx-build/ws/src/realsense-ros" checkout --detach FETCH_HEAD
fi

ROS_DISTRO="${ROS_DISTRO:-humble}"
# shellcheck disable=SC1091
set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u

echo "[realsense_camera/build] colcon build (realsense2_camera + msgs)"
cd "$PKG/rbnx-build/ws"
colcon build --symlink-install --packages-skip realsense2_description --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cd "$PKG"

FLAGS=(--mcp --ros2 --out-dir "$PKG/rbnx-build/codegen")
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)
echo "[realsense_camera/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

ROS2_IDL="$PKG/rbnx-build/codegen/ros2_idl"
echo "[realsense_camera/build] colcon build (Robonix ROS 2 interfaces)"
(cd "$ROS2_IDL" && colcon build --packages-up-to camera)

touch "$PKG/rbnx-build/.rbnx-built"
echo "[realsense_camera/build] done."
