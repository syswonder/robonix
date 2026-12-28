#!/usr/bin/env bash
# Host prep + zenoh router + rbnx boot for the JAKA Mini deployment.
#
# Usage:
#   bash start.sh [manifest]     # default: robots/jaka-mini-o6/robonix_manifest.yaml
#                                # (relative paths resolve from the main repo root)
#
# The rmw_zenohd router is owned by this script (PID file in rbnx-boot/);
# a router already running with a matching PID file is reused, not killed.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$DEPLOY_DIR/../.." && pwd -P)"
# The split arm + hand primitives (jaka_arm, o6_hand) and the in-tree
# primitives/services are referenced through ${ROBONIX_SOURCE_PATH}; default it
# to this repo root.
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$REPO_ROOT}"
ROS_SETUP="${RBNX_ROS_SETUP:-/opt/ros/humble/setup.bash}"
# Codegen must run with the deployment venv's Python. Its protobuf runtime is
# the pinned one (6.33.6); generating *_pb2 with the newer system protoc makes
# every primitive abort at import: "Runtime version cannot be older than the
# linked gencode version". rbnx boot inherits this for any inline package build.
if [[ -x "$DEPLOY_DIR/.venv/bin/python" ]]; then
  export RBNX_CODEGEN_PYTHON="${RBNX_CODEGEN_PYTHON:-$DEPLOY_DIR/.venv/bin/python}"
fi
MANIFEST="${1:-robots/jaka-mini-o6/robonix_manifest.yaml}"
BOOT_DIR="$DEPLOY_DIR/rbnx-boot"

# Runtime env for every boot child (ROS middleware vars, deployment venv on
# PATH, ...) lives in the manifest `env:` block — rbnx boot applies it
# itself. This script only owns what the manifest cannot express: the
# rmw_zenohd router lifecycle and the gitignored VLM secrets below.

# Pilot VLM (${VLM_BASE_URL} etc. in the manifest) and optional speech keys.
# Gitignored secrets file; create your own copy on a new machine. rbnx fails
# with a clear error if the VLM vars are still unset at boot.
if [[ -f "$DEPLOY_DIR/.vlmkey" ]]; then
  source "$DEPLOY_DIR/.vlmkey"
fi

# rbnx resolves the manifest from its own directory (rbnx-boot/, logs/ and
# the deployment venv stay in robots/jaka-mini-o6/), while boot runs from
# the main repo root so the manifest path below is repo-relative.
cd "$REPO_ROOT"
mkdir -p "$BOOT_DIR/logs"

# rmw_zenohd and every ROS 2 process below need the ROS library paths;
# relax `set -u` while sourcing setup.bash.
set +u
source "$ROS_SETUP"
set -u

ZENOH_ROUTER_BIN="/opt/ros/${ROS_DISTRO:-humble}/lib/rmw_zenoh_cpp/rmw_zenohd"
ZENOH_ROUTER_PID_FILE="$BOOT_DIR/rmw_zenohd.pid"
ZENOH_ROUTER_EXPECTED="$(readlink -f "$ZENOH_ROUTER_BIN")"
ROUTER_OWNED=0

router_alive_and_ours() {
  test -f "$ZENOH_ROUTER_PID_FILE" || return 1
  pid="$(cat "$ZENOH_ROUTER_PID_FILE")"
  [[ "$pid" =~ ^[0-9]+$ ]] || return 1
  kill -0 "$pid" 2>/dev/null || return 1
  actual="$(readlink -f "/proc/$pid/exe" 2>/dev/null || true)"
  test "$actual" = "$ZENOH_ROUTER_EXPECTED"
}

stop_owned_router() {
  if [[ "$ROUTER_OWNED" == 1 ]] && router_alive_and_ours; then
    pid="$(cat "$ZENOH_ROUTER_PID_FILE")"
    kill -TERM "$pid"
    for _ in $(seq 1 20); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL "$pid" 2>/dev/null || true
  fi
  if [[ "$ROUTER_OWNED" == 1 ]]; then
    rm -f "$ZENOH_ROUTER_PID_FILE"
  fi
}

cleanup() {
  stop_owned_router
  exit 130
}
trap cleanup INT TERM
trap stop_owned_router EXIT

router_port_open() {
  python3 - <<'PY'
import socket
with socket.create_connection(("127.0.0.1", 7447), timeout=0.2):
    pass
PY
}

if router_alive_and_ours; then
  echo "[start] reusing running rmw_zenohd (pid $(cat "$ZENOH_ROUTER_PID_FILE"))"
elif router_port_open; then
  # e.g. the systemd unit rbnx-zenoh-router owns it — not pid-file tracked,
  # so leave it alone (ROUTER_OWNED=0 keeps cleanup from killing it).
  echo "[start] reusing external Zenoh router on 127.0.0.1:7447"
else
  rm -f "$ZENOH_ROUTER_PID_FILE"  # stale pid file
  "$ZENOH_ROUTER_BIN" >"$BOOT_DIR/logs/rmw_zenohd.log" 2>&1 &
  echo "$!" >"$ZENOH_ROUTER_PID_FILE"
  ROUTER_OWNED=1

  ready=0
  for _ in $(seq 1 20); do
    if python3 - <<'PY'
import socket
with socket.create_connection(("127.0.0.1", 7447), timeout=0.2):
    pass
PY
    then
      ready=1
      break
    fi
    sleep 0.25
  done
  kill -0 "$(cat "$ZENOH_ROUTER_PID_FILE")"
  test "$ready" -eq 1 || {
    tail -n 80 "$BOOT_DIR/logs/rmw_zenohd.log"
    exit 1
  }
  echo "[start] rmw_zenohd ready on tcp/127.0.0.1:7447"
fi

# rbnx boot and its children (soma runtime reader, package start.sh) inherit
# the ROS environment sourced above. --no-update-check: skip the pre-boot
# per-package `git fetch` (offline / pinned cache; refresh via `rbnx update`).
rbnx boot -v --no-update-check -f "$MANIFEST"
