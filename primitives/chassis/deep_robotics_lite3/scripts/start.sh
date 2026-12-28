#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
if [[ -n "${LITE3_SIM_CONTAINER:-}" ]]; then
    if [[ "${LITE3_BACKEND-simulation}" != simulation || "${ROBONIX_LITE3_MODE-simulation}" != simulation ]]; then
        echo "LITE3_SIM_CONTAINER requires simulation" >&2
        exit 1
    fi
    api=$(rbnx path robonix-api)
    exec docker exec -i -w "$PWD" \
        -e LITE3_SIM_CONTAINER= -e LITE3_BACKEND=simulation -e ROBONIX_LITE3_MODE=simulation \
        -e RBNX_PACKAGE_ROOT="$PWD" -e LITE3_API_PATH="$api" -e RBNX_INSTANCE_NAME \
        -e ROBONIX_ATLAS -e ROBONIX_META_GRPC_ENDPOINT -e ROS_DOMAIN_ID -e RMW_IMPLEMENTATION \
        "$LITE3_SIM_CONTAINER" bash scripts/start.sh
fi
setup="${RBNX_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
if [[ -r "$setup" ]]; then source "$setup"; fi
set -u
api="${LITE3_API_PATH:-$(rbnx path robonix-api)}"
test -d "$api/robonix_api" || { echo "Cannot locate robonix-api at $api" >&2; exit 1; }
export PYTHONPATH="$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:$api:${PYTHONPATH:-}"
export ROBONIX_PROVIDER_BIND_HOST="${ROBONIX_PROVIDER_BIND_HOST:-127.0.0.1}"
python3 -c 'import rclpy, geometry_msgs.msg, nav_msgs.msg, sensor_msgs.msg, tf2_msgs.msg, quadruped_pb2'
exec python3 -m lite3_quadruped.main
