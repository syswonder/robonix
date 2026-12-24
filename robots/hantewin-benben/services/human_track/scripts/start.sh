#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# human_track start phase — native host process (no Docker). Sources the host
# ROS 2 installation (Jazzy), wires the robonix-api + codegen Python paths,
# and launches the atlas bridge. Config arrives via Driver(CMD_INIT, config_json).
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

ROS_DISTRO="${ROS_DISTRO:-humble}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "[human_track/start] ERR: ROS 2 not found at $ROS_SETUP" >&2
    echo "[human_track/start]      install ROS 2 Jazzy or set ROS_DISTRO" >&2
    exit 2
fi
# shellcheck disable=SC1091
set +u; source "$ROS_SETUP"; set -u

export PYTHONPATH="$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
if ROBONIX_PY="$(rbnx path robonix-api 2>/dev/null)"; then
    export PYTHONPATH="$ROBONIX_PY:$PYTHONPATH"
fi
if [[ -n "${ROBONIX_SOURCE_PATH:-}" ]]; then
    export PYTHONPATH="${ROBONIX_SOURCE_PATH}/pylib/robonix-api:${PYTHONPATH}"
fi

PY="${HUMAN_TRACK_PYTHON:-python3}"
exec "$PY" -m human_track.atlas_bridge
