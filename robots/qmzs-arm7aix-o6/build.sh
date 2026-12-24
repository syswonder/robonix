#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Build the full robot deployment: fetch the primitives/services/skills listed in
# the manifest into rbnx-boot/cache and run codegen/colcon builds.
# The first run clones and compiles the vendored OrbbecSDK_ROS2 (slow, one time only).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"
if [[ -f "$ROOT/.env" ]]; then set -a; source "$ROOT/.env"; set +a; fi
source "$ROOT/ros2_env.sh"
# Clear the already-sourced ROS overlay during the build: it shadows the standard
# message packages under /opt/ros (e.g. sensor_msgs without colcon targets),
# which makes the vendored OrbbecSDK_ROS2 build fail. Each package's
# scripts/build.sh sources /opt/ros/humble itself; the build phase does not need
# the overlay.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
if [[ ! -x "$RBNX_PYTHON" ]]; then echo "Python environment missing; run ./setup.sh first" >&2; exit 1; fi
if ! command -v rbnx >/dev/null 2>&1; then echo "rbnx not found; check the Robonix installation and PATH." >&2; exit 1; fi
manifest="${ROBONIX_MANIFEST:-$ROOT/robonix_manifest.yaml}"
if [[ "$manifest" != /* ]]; then manifest="$ROOT/$manifest"; fi
if [[ ! -f "$manifest" ]]; then echo "Robonix manifest not found: $manifest" >&2; exit 1; fi
export ROBONIX_MANIFEST="$manifest"
exec rbnx build -f "$manifest" "$@"
