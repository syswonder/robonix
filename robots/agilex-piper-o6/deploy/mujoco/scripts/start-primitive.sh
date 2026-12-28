#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Start a primitive process inside the robonix-ros-humble container.
#
# Reference: reference/scripts/start-primitive.sh, differences:
#   - default container name is robonix-ros-humble
#   - the deployment root inside the container is /workspace/mujoco (repository root mount point)
#   - additionally injects ROS_DOMAIN_ID for isolation
set -euo pipefail
PKG="${1:?package directory required}"
MODULE="${2:?python module required}"
DEFAULT_PROVIDER="${3:?default provider id required}"
PROVIDER="${RBNX_INSTANCE_NAME:-$DEFAULT_PROVIDER}"

CT="${ROBONIX_SIM_CONTAINER:-robonix-ros-humble}"
IN_ROOT="${ROBONIX_SIM_IN_ROOT:-/workspace/mujoco}"

# Local (no Docker) fallback: start the same primitive module natively in the host ROS 2 environment.
# The original container path below is kept unchanged; the fallback is used only when no usable
# docker or container is available on this host.
if ! command -v docker >/dev/null 2>&1 || ! docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "$CT"; then
  ROOT_HOST="$(cd "$(dirname "$0")/.." && pwd)"
  ROBONIX_API_PY="$(rbnx path robonix-api 2>/dev/null || true)"
  echo "[primitive] docker/container $CT unavailable; native fallback for $PROVIDER (ROOT_HOST=$ROOT_HOST)" >&2
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  cd "$ROOT_HOST/$PKG"
  export ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}"
  export ROBONIX_ADVERTISE_HOST="127.0.0.1"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}"
  export RBNX_INSTANCE_NAME="$PROVIDER"
  export RBNX_PACKAGE_ROOT="$ROOT_HOST/$PKG"
  export SIM_PROVIDER_ID="$PROVIDER"
  export PYTHONPATH="$ROBONIX_API_PY:$ROOT_HOST/$PKG/rbnx-build/codegen/proto_gen:$ROOT_HOST/$PKG/rbnx-build/codegen/robonix_mcp_types:$ROOT_HOST:$ROOT_HOST/$PKG:${PYTHONPATH:-}"
  exec python3 -u -m "$MODULE" "mujoco-robonix-provider=$PROVIDER"
fi

exec docker exec \
  -w "$IN_ROOT/$PKG" \
  -e ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}" \
  -e ROBONIX_ADVERTISE_HOST="127.0.0.1" \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}" \
  -e RBNX_INSTANCE_NAME="$PROVIDER" \
  -e RBNX_PACKAGE_ROOT="$IN_ROOT/$PKG" \
  -e SIM_PROVIDER_ID="$PROVIDER" \
  -e PYTHONPATH="/robonix/pylib/robonix-api:$IN_ROOT/$PKG/rbnx-build/codegen/proto_gen:$IN_ROOT/$PKG/rbnx-build/codegen/robonix_mcp_types:$IN_ROOT" \
  "$CT" bash -lc "source /opt/ros/humble/setup.bash && exec python3 -m $MODULE mujoco-robonix-provider=$PROVIDER"
