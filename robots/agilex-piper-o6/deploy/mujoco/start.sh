#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# One-shot launcher for the Piper + LinkerHand MuJoCo simulation deployment
#
# Three lifecycles (matching the "startup and dependency isolation" section of the integration guide):
#   1. ROS 2 side: bridge_node inside the robonix-ros-humble container
#      (robot TF/URDF is published by the shared robot_description primitive started by rbnx boot)
#   2. Simulation service: piper_linker_sim/server.py (connects to the bridge, PID recorded in .sim.pid)
#   3. Robonix: rbnx boot
#
# Default ports: sim 8010, bridge ws 8775 / health 8776, ROS_DOMAIN_ID 23.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
export ROBONIX_DEPLOY_DIR="$DEPLOY_DIR"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

SIM_DIR="$(cd "$DEPLOY_DIR/piper_linker_sim" && pwd)"
SIM_PORT="${SIM_PORT:-8010}"
SIM_URL="${SIM_URL:-http://127.0.0.1:$SIM_PORT}"
BRIDGE_WS_URL="${BRIDGE_WS_URL:-ws://127.0.0.1:8775}"
BRIDGE_HEALTH_URL="${BRIDGE_HEALTH_URL:-http://127.0.0.1:8776}"
CONTAINER="${CONTAINER:-robonix-ros-humble}"
SIM_PID_FILE="$DEPLOY_DIR/.sim.pid"
SIM_LOG="$DEPLOY_DIR/sim.log"

# Load .env
if [[ -f "$DEPLOY_DIR/.env" ]]; then
  set -a
  source "$DEPLOY_DIR/.env"
  set +a
fi

sim_healthy() {
  curl -sf -m 2 "$SIM_URL/state" >/dev/null 2>&1
}

# -- 1. ROS 2 side (container) -------------------------------------------------
if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  bash "$DEPLOY_DIR/ros/run_bridge.sh"
else
  echo "[start] ERROR: container $CONTAINER not running - start it first:" >&2
  echo "  docker run -d --name $CONTAINER --net host --ipc host --user \"$(id -u):$(id -g)\" -e HOME=/tmp -v \"$DEPLOY_DIR:/workspace/mujoco\" -v \"${ROBONIX_SOURCE_PATH:-<robonix-checkout>}/pylib:/robonix/pylib:ro\" robonix-ros:humble sleep infinity" >&2
  exit 1
fi

# -- 2. Simulation service (with bridge client) --------------------------------
bash "$DEPLOY_DIR/scripts/fetch-assets.sh"
export PIPER_MUJOCO_MODEL_DIR="$DEPLOY_DIR/rbnx-build/assets/mujoco"

if sim_healthy; then
  echo "[start] sim already running at $SIM_URL (bridge connection status: $BRIDGE_HEALTH_URL/health)"
else
  echo "[start] launching sim: $SIM_DIR/server.py (port $SIM_PORT, bridge $BRIDGE_WS_URL)"
  # exec: makes the recorded $! the python process itself (the subshell is replaced, PID unchanged)
  ( cd "$SIM_DIR" && exec env MUJOCO_GL="${MUJOCO_GL:-egl}" PORT="$SIM_PORT" \
      BRIDGE_WS_URL="$BRIDGE_WS_URL" \
      "$DEPLOY_DIR/.venv/bin/python" server.py \
      >"$SIM_LOG" 2>&1 ) &
  echo $! >"$SIM_PID_FILE"
  for i in $(seq 1 30); do
    sim_healthy && break
    sleep 1
  done
  if sim_healthy; then
    echo "[start] sim up at $SIM_URL (pid $(cat "$SIM_PID_FILE"), log $SIM_LOG)"
  else
    echo "[start] ERROR: sim failed to become healthy within 30s - see $SIM_LOG" >&2
    exit 1
  fi
fi

# Wait for the bridge to receive a state frame (sim -> ROS link ready)
for i in $(seq 1 15); do
  curl -sf -m 2 "$BRIDGE_HEALTH_URL/health" 2>/dev/null | grep -q '"ok": *true' && break
  sleep 1
done
curl -sf -m 2 "$BRIDGE_HEALTH_URL/health" | head -c 200; echo

# -- 3. Robonix -----------------------------------------------------------------
echo "[start] booting robonix deploy: $DEPLOY_DIR"
rbnx boot --no-update-check -f "$DEPLOY_DIR/robonix_manifest.yaml" "$@"
