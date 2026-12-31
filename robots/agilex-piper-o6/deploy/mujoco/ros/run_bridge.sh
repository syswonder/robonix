#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Start the ROS 2 side inside the robonix-ros-humble container: bridge_node only.
# Robot URDF/TF is published by the shared robot_description primitive started by
# rbnx boot (it fetches the canonical URDF from Soma); this script no longer
# installs or starts robot_state_publisher.
#
# Usage (host): bash ros/run_bridge.sh [--setup-only]
#
# Isolation: ROS_DOMAIN_ID=23 (avoids robonix containers of other projects on this host), rmw fastrtps.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONTAINER="${CONTAINER:-robonix-ros-humble}"
DOMAIN="${ROS_DOMAIN_ID:-23}"
# The launcher uses 8775/8776 so they do not collide with the bridge's generic defaults.
WS_PORT="${BRIDGE_WS_PORT:-8775}"
HEALTH_PORT="${BRIDGE_HEALTH_PORT:-8776}"
IN_ROOT="${ROBONIX_SIM_IN_ROOT:-/workspace/mujoco}"  # mount path inside the container (repository root)
IMAGE="robonix-ros:humble"                           # generic image/tag for the commit below

# -- 1. One-time dependencies ---------------------------------------------------
if ! docker exec "$CONTAINER" python3 -c "import websockets, grpc" 2>/dev/null; then
    if ! docker exec "$CONTAINER" python3 -m pip --version >/dev/null 2>&1; then
        echo "[bridge] installing python3-pip in $CONTAINER ..."
        docker exec -u 0 "$CONTAINER" bash -c 'apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends python3-pip && rm -rf /var/lib/apt/lists/*'
    fi
    echo "[bridge] installing websockets/grpcio/protobuf/fastmcp in $CONTAINER ..."
    # grpcio+protobuf: required to bootstrap the robonix_api provider; fastmcp: MCP tool registration
    docker exec -u 0 -e HOME=/root "$CONTAINER" python3 -m pip install -q --no-cache-dir \
        'websockets>=13' 'grpcio' 'protobuf' 'fastmcp<4'
    # Persist into the image so the dependencies survive container recreation
    docker commit "$CONTAINER" "$IMAGE" >/dev/null && echo "[bridge] committed to $IMAGE"
fi
[[ "${1:-}" == "--setup-only" ]] && { echo "[bridge] setup done"; exit 0; }

# -- 2. Start bridge_node --------------------------------------------------------
# [b] brackets keep pkill from matching its own shell; -9: rclpy swallows SIGTERM (see bridge_node.py)
docker exec "$CONTAINER" bash -c "pkill -9 -f '[b]ridge_node.py'" 2>/dev/null || true
sleep 1
docker exec -d "$CONTAINER" bash -c "
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export BRIDGE_WS_PORT=$WS_PORT BRIDGE_HEALTH_PORT=$HEALTH_PORT
    exec python3 $IN_ROOT/sim/bridge_node.py > /tmp/bridge.log 2>&1
"
sleep 2
if ! docker exec "$CONTAINER" bash -c "curl -sf -m 2 http://127.0.0.1:$HEALTH_PORT/health >/dev/null"; then
    echo "[bridge] ERROR: bridge is not listening on :$HEALTH_PORT - the port may be in use, see /tmp/bridge.log" >&2
    docker exec "$CONTAINER" tail -5 /tmp/bridge.log >&2 || true
    exit 1
fi
echo "[bridge] bridge_node started (ws :$WS_PORT, health :$HEALTH_PORT, log: docker exec $CONTAINER cat /tmp/bridge.log)"

cat <<EOF

[bridge] verify (start the simulation first: see start.sh or run it manually with BRIDGE_WS_URL):
  docker exec $CONTAINER bash -c 'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=$DOMAIN && ros2 topic list'
  docker exec $CONTAINER bash -c 'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=$DOMAIN && ros2 topic echo /joint_states --once'
EOF
