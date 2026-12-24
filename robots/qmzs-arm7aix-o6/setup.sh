#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Prepare the deployment .venv (--system-site-packages, reusing ROS 2 Humble's
# rclpy/message packages) and check dependencies.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
ROS_SETUP="${RBNX_ROS_SETUP:-/opt/ros/humble/setup.bash}"
VENV="$ROOT/.venv"
if [[ ! -f "$ROS_SETUP" ]]; then echo "ROS 2 Humble not found: $ROS_SETUP" >&2; exit 1; fi
if ! command -v rbnx >/dev/null 2>&1; then echo "rbnx not found; complete the Robonix installation and configure PATH first." >&2; exit 1; fi
if ! rbnx path robonix-api >/dev/null 2>&1; then
  echo "Robonix source path is not configured; run rbnx setup /path/to/robonix." >&2
  exit 1
fi
set +u
source "$ROS_SETUP"
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then echo "Current ROS_DISTRO=${ROS_DISTRO:-unset}; this deployment requires ROS 2 Humble." >&2; exit 1; fi
if [[ ! -x "$VENV/bin/python" ]]; then python3 -m venv --system-site-packages "$VENV"; fi
"$VENV/bin/python" -m pip install --upgrade pip setuptools wheel
"$VENV/bin/python" -m pip install -r "$ROOT/requirements.txt"
"$VENV/bin/python" - <<'PYIMPORT'
import geometry_msgs.msg, numpy, rclpy, serial, sensor_msgs.msg, std_msgs.msg, yaml
print("ROS 2, message types, and Python dependencies are ready")
PYIMPORT
printf 'Robonix: '
rbnx --version
echo "Python environment: $VENV"
