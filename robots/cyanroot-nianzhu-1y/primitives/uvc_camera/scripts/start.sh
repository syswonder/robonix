#!/usr/bin/env bash
# Start phase (`rbnx boot` / `rbnx start`): activate the venv built by
# scripts/build.sh and run the primitive. Installs nothing.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

# camera/rgb is a ROS 2 topic: rclpy and sensor_msgs come from the host ROS 2.
ROS_SETUP="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
if [[ -f "$ROS_SETUP" ]]; then
    set +u  # ROS setup scripts read unset variables
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    set -u
else
    echo "[start] warning: $ROS_SETUP not found; the camera/rgb topic needs ROS 2" >&2
fi

export VIRTUAL_ENV="$PKG/rbnx-build/venv"
export PATH="$VIRTUAL_ENV/bin:$PATH"
export PYTHONPATH="$PKG:$PKG/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}"
exec "$VIRTUAL_ENV/bin/python" -m uvc_camera
