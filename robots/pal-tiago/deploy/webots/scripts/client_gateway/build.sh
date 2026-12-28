#!/usr/bin/env bash
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/../../../../../.." && pwd)/services/client_gateway}"
ROOT="$(cd "$PKG/../.." && pwd)"
SIM_CT="${ROBONIX_SIM_CONTAINER:-robonix_tiago_sim}"

cd "$ROOT"
rm -f "$PKG/rbnx-build/webots-runtime.ready"
bash robots/pal-tiago/deploy/webots/scripts/run_python_codegen.sh "$PKG" --mcp --ros2
mkdir -p "$PKG/rbnx-build"
uv export --quiet --locked --package robonix-client-gateway --no-emit-workspace --no-dev \
    --output-file "$PKG/rbnx-build/requirements.txt"

if [[ "$(docker inspect -f '{{.State.Running}}' "$SIM_CT" 2>/dev/null)" == true ]]; then
    bash robots/pal-tiago/deploy/webots/scripts/client_gateway/prepare.sh
else
    echo "[client-gateway/build] $SIM_CT is not running; the rest is built when the Gateway starts"
fi
