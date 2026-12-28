#!/usr/bin/env bash
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/../../../../../.." && pwd)/services/client_gateway}"
ROOT="$(cd "$PKG/../.." && pwd)"
SIM_CT="${ROBONIX_SIM_CONTAINER:-robonix_tiago_sim}"
CONTAINER_PKG="${ROBONIX_GATEWAY_CONTAINER_PKG:-/robonix_pkgs/client_gateway}"
source "$ROOT/robots/pal-tiago/deploy/webots/scripts/container_network.sh"
ATLAS="$(resolve_container_atlas_endpoint "$SIM_CT")"
NO_PROXY_VALUE="$(append_no_proxy_hosts "${NO_PROXY:-localhost,127.0.0.1}" "${ATLAS%:*}")"

if [[ ! -f "$PKG/rbnx-build/webots-runtime.ready" ||
      ! -x "$PKG/rbnx-build/webots-venv/bin/python" ||
      ! -f "$PKG/rbnx-build/codegen/ros2_idl/install/setup.bash" ]]; then
    bash "$ROOT/robots/pal-tiago/deploy/webots/scripts/client_gateway/prepare.sh"
fi
exec docker exec \
    -e ROBONIX_ATLAS="$ATLAS" \
    -e ROBONIX_ADVERTISE_HOST="$(resolve_advertise_host)" \
    -e ROBONIX_DRIVER_CONTRACT_ID="${ROBONIX_DRIVER_CONTRACT_ID-robonix/lifecycle/driver}" \
    -e ROBONIX_PKG_HOST_DIR="$PKG" \
    -e ROBONIX_DRIVER_ALLOW_OLD_ARTIFACT_FALLBACK \
    -e ROBONIX_GATEWAY_PANEL_ORIGIN_TEMPLATE \
    -e ROBONIX_GATEWAY_TOKEN_FILE \
    -e NO_PROXY="$NO_PROXY_VALUE" -e no_proxy="$NO_PROXY_VALUE" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}" \
    -e ROS_DOMAIN_ID \
    -e SCRIBE_LOG_DIR \
    -e RBNX_INSTANCE_NAME \
    -e PKG="$CONTAINER_PKG" \
    "$SIM_CT" bash -lc '
        set -eo pipefail
        source /opt/ros/humble/setup.bash
        source "$PKG/rbnx-build/codegen/ros2_idl/install/setup.bash"
        cd "$PKG"
        export PYTHONPATH="$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:/robonix_pkgs/pylib/robonix-api:${PYTHONPATH:-}"
        exec rbnx-build/webots-venv/bin/python -m client_gateway.main "$@"
    ' client-gateway "$@"
