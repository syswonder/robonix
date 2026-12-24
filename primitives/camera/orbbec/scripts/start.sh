#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
setup="${RBNX_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
if [[ -r "$setup" ]]; then source "$setup"; fi
if [[ -n "${ORBBEC_ROS_SETUP:-}" ]]; then source "$ORBBEC_ROS_SETUP"; fi
set -u
if ! command -v ros2 >/dev/null || ! ros2 pkg prefix orbbec_camera; then
    echo "Missing ROS 2 or external orbbec_camera. Set RBNX_ROS_SETUP and ORBBEC_ROS_SETUP (see README)." >&2
    exit 1
fi
if [[ -n "${RMW_IMPLEMENTATION:-}" ]]; then ros2 pkg prefix "$RMW_IMPLEMENTATION"; fi
export PYTHONPATH="$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:$(rbnx path robonix-api):${PYTHONPATH:-}"
python3 -c 'import rclpy, sensor_msgs.msg, geometry_msgs.msg, tf2_ros, cv2, PIL, camera_mcp'
export ROBONIX_PROVIDER_BIND_HOST="${ROBONIX_PROVIDER_BIND_HOST:-127.0.0.1}"
exec python3 -m orbbec_camera.main
