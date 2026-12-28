#!/usr/bin/env bash
set -euo pipefail

SIM_CT="${ROBONIX_SIM_CONTAINER:-robonix_tiago_sim}"
docker exec "$SIM_CT" bash -lc \
    'pkill -TERM -f "[w]ebots-venv/bin/python -m client_gateway.main" 2>/dev/null || true'
