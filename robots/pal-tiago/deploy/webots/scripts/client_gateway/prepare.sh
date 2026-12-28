#!/usr/bin/env bash
# The part of the Gateway build that runs in the simulator container.
set -euo pipefail

SIM_CT="${ROBONIX_SIM_CONTAINER:-robonix_tiago_sim}"
CONTAINER_PKG="${ROBONIX_GATEWAY_CONTAINER_PKG:-/robonix_pkgs/client_gateway}"

docker exec -e PKG="$CONTAINER_PKG" "$SIM_CT" bash -lc '
    set -eo pipefail
    # The container runs as root; leave the files to the owner of the package.
    trap "chown -R \"\$(stat -c %u:%g \"\$PKG\")\" \"\$PKG/rbnx-build\"" EXIT
    source /opt/ros/humble/setup.bash
    cd "$PKG/rbnx-build/codegen/ros2_idl"
    # Humble supplies the standard interface packages.
    colcon build --packages-select map
    source install/setup.bash
    cd "$PKG"
    python3 -m venv --without-pip --system-site-packages rbnx-build/webots-venv
    rbnx-build/webots-venv/bin/python -m pip install --disable-pip-version-check -r rbnx-build/requirements.txt
    rbnx-build/webots-venv/bin/python -c "import fastapi, rclpy, tf2_ros, uvicorn; from map.msg import MapLifecycle; from rclpy.type_support import check_for_type_support; check_for_type_support(MapLifecycle)"
    touch rbnx-build/webots-runtime.ready
'
