#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Stop the deployment: rbnx shutdown; sim and in-container ROS processes are cleaned up together.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
CONTAINER="${CONTAINER:-robonix-ros-humble}"

cd "$DEPLOY_DIR"
rbnx shutdown -f robonix_manifest.yaml || true

# bridge inside the container (robot_state_publisher is the shared robot_description
# primitive and is stopped by rbnx shutdown; this deploy no longer starts its own)
# [b] brackets keep pkill from matching its own shell; -9: rclpy swallows SIGTERM
if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  docker exec "$CONTAINER" bash -c "pkill -9 -f '[b]ridge_node.py'" 2>/dev/null || true
  echo "[stop] bridge stopped in $CONTAINER"
fi

# sim (if launched by this deployment)
SIM_PID_FILE="$DEPLOY_DIR/.sim.pid"
if [[ -f "$SIM_PID_FILE" ]]; then
  PID="$(cat "$SIM_PID_FILE")"
  if kill -0 "$PID" 2>/dev/null; then
    kill "$PID" 2>/dev/null || true
    for i in $(seq 1 10); do kill -0 "$PID" 2>/dev/null || break; sleep 1; done
    kill -9 "$PID" 2>/dev/null || true
    echo "[stop] sim (pid $PID) stopped"
  fi
  rm -f "$SIM_PID_FILE"
fi
echo "[stop] done (container $CONTAINER left running)"
