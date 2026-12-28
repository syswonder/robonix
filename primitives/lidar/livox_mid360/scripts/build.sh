#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build phase: fetch/use pinned Livox-SDK/livox_ros_driver2, apply
# src/livox_ros_driver2.patch, colcon-build it, then run rbnx codegen.
#
# Set LIVOX_ROS_DRIVER2_SRC to a pre-cloned (and patched) checkout if offline.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
CLEAN="${RBNX_BUILD_CLEAN:-}"
UPSTREAM_URL="https://github.com/Livox-SDK/livox_ros_driver2.git"
UPSTREAM_REV="6b9356cadf77084619ba406e6a0eb41163b08039"

if [[ "$CLEAN" == "1" ]]; then
    echo "[mid360_lidar/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi
mkdir -p rbnx-build/ws/src rbnx-build/data

DRIVER_DST="$PKG/rbnx-build/ws/src/livox_ros_driver2"
if [[ -n "${LIVOX_ROS_DRIVER2_SRC:-}" ]]; then
    ln -snf "$LIVOX_ROS_DRIVER2_SRC" "$DRIVER_DST"
elif [[ ! -d "$DRIVER_DST" ]]; then
    echo "[mid360_lidar/build] fetching Livox-SDK/livox_ros_driver2 @ ${UPSTREAM_REV:0:12}"
    git init "$DRIVER_DST"
    git -C "$DRIVER_DST" remote add origin "$UPSTREAM_URL"
    git -C "$DRIVER_DST" fetch --depth 1 origin "$UPSTREAM_REV"
    git -C "$DRIVER_DST" checkout --detach FETCH_HEAD
    if [[ -f "$PKG/src/livox_ros_driver2.patch" ]]; then
        git -C "$DRIVER_DST" apply "$PKG/src/livox_ros_driver2.patch"
    fi
fi

if [[ ! -f "$DRIVER_DST/package.xml" && -f "$DRIVER_DST/package_ROS2.xml" ]]; then
    cp "$DRIVER_DST/package_ROS2.xml" "$DRIVER_DST/package.xml"
fi

ROS_DISTRO="${ROS_DISTRO:-humble}"
# shellcheck disable=SC1091
set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u

echo "[mid360_lidar/build] colcon build (livox_ros_driver2, ROS_DISTRO=${ROS_DISTRO})"
cd "$PKG/rbnx-build/ws"
colcon build --symlink-install --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DBUILD_TESTING=OFF
cd "$PKG"

FLAGS=(--ros2 --out-dir "$PKG/rbnx-build/codegen")
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)
echo "[mid360_lidar/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

ROS2_IDL="$PKG/rbnx-build/codegen/ros2_idl"
echo "[mid360_lidar/build] colcon build (Robonix ROS 2 interfaces)"
(cd "$ROS2_IDL" && colcon build --packages-up-to lidar)

touch "$PKG/rbnx-build/.rbnx-built"
echo "[mid360_lidar/build] done."
