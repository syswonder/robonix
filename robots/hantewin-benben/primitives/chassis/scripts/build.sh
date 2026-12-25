#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build phase: rbnx codegen so the driver can import atlas_pb2,
# chassis_pb2, std_msgs_pb2, and robonix_contracts_pb2_grpc.
#
# This primitive does NOT have its own ROS workspace — it depends on the
# system-level ROS 2 installation for geometry_msgs and nav_msgs.
# Codegen output goes into rbnx-build/codegen/.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

CLEAN="${RBNX_BUILD_CLEAN:-}"
FLAGS=(--mcp --ros2)
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)

# Fetch the vendor TBox SDK shared library from the Robonix Hub asset library
# (it is not committed to Git; see NOTICE). SHA-256-pinned and cached under
# ~/.cache/robonix/assets/. Fill TBOX_SDK_URL / TBOX_SDK_SHA256 once the asset
# is approved on Hub.
TBOX_LIB="$PKG/chassis_driver/tbox_sdk/lib/libtbox_sdk_cpp.so"
if [[ ! -f "$TBOX_LIB" ]]; then
    ASSET_URL="${TBOX_SDK_URL:-https://hub.robonix.cn/download/robot-assets/other/hantewin-benben-tbox-sdk/v1/libtbox_sdk_cpp.tar.gz}"
    ASSET_SHA256="${TBOX_SDK_SHA256:-1f740711a0ab69096a440a5a7ad656ef0b6b54716b94245b2464c6e1ed5b6898}"
    CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
    mkdir -p "$CACHE_DIR" "$(dirname "$TBOX_LIB")"
    CACHED="$CACHE_DIR/libtbox_sdk_cpp.tar.gz"
    if [[ ! -f "$CACHED" ]]; then
        echo "[benben_chassis/build] downloading TBox SDK archive from Robonix Hub"
        curl -fL --retry 3 "$ASSET_URL" -o "$CACHED.part"
        if [[ -n "$ASSET_SHA256" ]]; then
            echo "${ASSET_SHA256}  ${CACHED}.part" | sha256sum -c -
        else
            echo "[benben_chassis/build] WARNING: TBOX_SDK_SHA256 unset; skipping checksum" >&2
        fi
        mv "$CACHED.part" "$CACHED"
    fi
    tar xzf "$CACHED" -C "$(dirname "$TBOX_LIB")"
fi

echo "[benben_chassis/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

# Build the ROS 2 IDL overlay so rclpy type-support is available.
if [[ -d "$PKG/rbnx-build/codegen/ros2_idl" ]]; then
  ROS_DISTRO="${ROS_DISTRO:-humble}"
  set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u
  echo "[benben_chassis/build] colcon build (Robonix ROS 2 interfaces)"
  (cd "$PKG/rbnx-build/codegen/ros2_idl" && colcon build)
fi

touch "$PKG/rbnx-build/.rbnx-built"
echo "[benben_chassis/build] done."
