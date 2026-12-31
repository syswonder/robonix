#!/usr/bin/env bash
set -euo pipefail

sim_dir="$(cd "$(dirname "$0")" && pwd)"
exec docker exec -e SIM_DIR="$sim_dir" -e RBNX_INSTANCE_NAME -e ROS_DOMAIN_ID -e RMW_IMPLEMENTATION \
  -e ROBONIX_ATLAS -e ROBONIX_META_GRPC_ENDPOINT \
  -e ROBONIX_GATEWAY_TOKEN_FILE -e ROBONIX_GATEWAY_PANEL_ORIGIN_TEMPLATE \
  "${LITE3_SIM_CONTAINER:?}" bash -lc '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source "$SIM_DIR/rbnx-build/gateway/install/setup.bash"
    cd /workspace/robonix/services/client_gateway
    codegen="$PWD/rbnx-build/codegen"
    export PYTHONPATH="/workspace/robonix/pylib/robonix-api:$codegen/proto_gen:$codegen/robonix_mcp_types:${PYTHONPATH:-}"
    exec python3 -m client_gateway.main "$@"
  ' client-gateway "$@"
