#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build the ROS Humble MoveIt stack and generate Robonix contract bindings.
# Requires ROS Humble, colcon and MoveIt packages listed in README.md.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
CLEAN="${RBNX_BUILD_CLEAN:-}"

if [[ "$CLEAN" == "1" ]]; then
    echo "[piper_moveit/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi
mkdir -p rbnx-build/ws/src rbnx-build/data

SOURCE_ROOT="${ROBONIX_SOURCE_PATH:-$(cd "$PKG/../../../.." && pwd)}"
PIPER_ROS="$PKG/rbnx-build/piper_ros"
bash "$SOURCE_ROOT/primitives/arm/agilex_piper/scripts/prepare_piper_ros.sh" "$PIPER_ROS" "$PKG/patches/piper_ros.patch"
for sub in piper_msgs piper_humble piper_moveit; do
    ln -snf "$PIPER_ROS/src/$sub" "$PKG/rbnx-build/ws/src/$sub"
done
ln -snf "$SOURCE_ROOT/primitives/arm/agilex_piper/src/graspnet_msgs" "$PKG/rbnx-build/ws/src/graspnet_msgs"
ln -snf "$PKG/src/piper_moveit_control" "$PKG/rbnx-build/ws/src/piper_moveit_control"
bash "$PKG/../../scripts/fetch_assets.sh"
ln -snf "$PKG/../../urdf" "$PKG/rbnx-build/ws/src/piper_description"

ROS_DISTRO="${ROS_DISTRO:-humble}"
# shellcheck disable=SC1091
set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u

echo "[piper_moveit/build] colcon build (full piper_moveit stack)"
cd "$PKG/rbnx-build/ws"
colcon build --symlink-install \
    --event-handlers console_direct+ \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
cd "$PKG"

FLAGS=(--out-dir "$PKG/rbnx-build/codegen" --mcp)
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)
echo "[piper_moveit/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

touch "$PKG/rbnx-build/.rbnx-built"
echo "[piper_moveit/build] done."
