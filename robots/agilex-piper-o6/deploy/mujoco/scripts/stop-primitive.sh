#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Stop the primitive process for the given provider inside the container.
# Reference: reference/scripts/stop-primitive.sh
set -euo pipefail

DEFAULT_PROVIDER="${1:?default provider id required}"
PROVIDER="${RBNX_INSTANCE_NAME:-$DEFAULT_PROVIDER}"
CT="${ROBONIX_SIM_CONTAINER:-robonix-ros-humble}"

# Local (no Docker) fallback: terminate the same primitive process started natively.
if ! command -v docker >/dev/null 2>&1 || ! docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "$CT"; then
  pkill -f "[m]ujoco-robonix-provider=$PROVIDER" 2>/dev/null || true
  exit 0
fi

# The marker is appended by start-primitive.sh and uniquely identifies one deployment instance in the shared container
docker exec "$CT" pkill -9 -f "[m]ujoco-robonix-provider=$PROVIDER" 2>/dev/null || true
