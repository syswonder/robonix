#!/usr/bin/env bash
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/../../../.." && pwd)/services/client_gateway}"
ROOT="$(cd "$PKG/../.." && pwd)"
SIM_CT="${ROBONIX_SIM_CONTAINER:-robonix_tiago_sim}"
CONTAINER_PKG="${ROBONIX_GATEWAY_CONTAINER_PKG:-/robonix_pkgs/client_gateway}"

cd "$ROOT"
rm -f "$PKG/rbnx-build/webots-runtime.ready"
bash examples/webots/scripts/run_python_codegen.sh "$PKG" --mcp --ros2
mkdir -p "$PKG/rbnx-build"
uv export --quiet --locked --package robonix-client-gateway --no-emit-workspace --no-dev \
    --output-file "$PKG/rbnx-build/requirements.txt"

docker exec -e PKG="$CONTAINER_PKG" "$SIM_CT" bash -lc '
    set -eo pipefail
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
