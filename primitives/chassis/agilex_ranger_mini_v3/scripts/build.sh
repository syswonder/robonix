#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build phase: fetch/use pinned agilexrobotics/ranger_ros2 and ugv_sdk,
# colcon-build them, then run rbnx codegen.
#
# Set RANGER_ROS2_SRC and UGV_SDK_SRC to pre-cloned checkouts if offline.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
CLEAN="${RBNX_BUILD_CLEAN:-}"
RANGER_REV="30acf919fd733c0f81a7596675bd41733dc83c47"
UGV_REV="f2704eacdc90357078cd93ec60aae08bb4baab35"

if [[ "$CLEAN" == "1" ]]; then
    echo "[ranger_chassis/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi
mkdir -p rbnx-build/ws/src rbnx-build/data

fetch_pinned() {
    local url="$1" rev="$2" dst="$3"
    git init "$dst"
    git -C "$dst" remote add origin "$url"
    git -C "$dst" fetch --depth 1 origin "$rev"
    git -C "$dst" checkout --detach FETCH_HEAD
}

if [[ -n "${RANGER_ROS2_SRC:-}" ]]; then
    ln -snf "$RANGER_ROS2_SRC" "$PKG/rbnx-build/ws/src/ranger_ros2"
elif [[ ! -d "$PKG/rbnx-build/ws/src/ranger_ros2" ]]; then
    echo "[ranger_chassis/build] fetching agilexrobotics/ranger_ros2 @ ${RANGER_REV:0:12}"
    fetch_pinned "https://github.com/agilexrobotics/ranger_ros2.git" "$RANGER_REV" "$PKG/rbnx-build/ws/src/ranger_ros2"
fi

if [[ -n "${UGV_SDK_SRC:-}" ]]; then
    ln -snf "$UGV_SDK_SRC" "$PKG/rbnx-build/ws/src/ugv_sdk"
elif [[ ! -d "$PKG/rbnx-build/ws/src/ugv_sdk" ]]; then
    echo "[ranger_chassis/build] fetching agilexrobotics/ugv_sdk @ ${UGV_REV:0:12}"
    fetch_pinned "https://github.com/agilexrobotics/ugv_sdk.git" "$UGV_REV" "$PKG/rbnx-build/ws/src/ugv_sdk"
fi

ROS_DISTRO="${ROS_DISTRO:-humble}"
# shellcheck disable=SC1091
set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u

echo "[ranger_chassis/build] colcon build (ranger_ros2 + ugv_sdk)"
cd "$PKG/rbnx-build/ws"
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cd "$PKG"

FLAGS=(--ros2 --out-dir "$PKG/rbnx-build/codegen")
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)
echo "[ranger_chassis/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

ROS2_IDL="$PKG/rbnx-build/codegen/ros2_idl"
echo "[ranger_chassis/build] colcon build (Robonix ROS 2 interfaces)"
(cd "$ROS2_IDL" && colcon build --packages-up-to chassis)

touch "$PKG/rbnx-build/.rbnx-built"
echo "[ranger_chassis/build] done."
