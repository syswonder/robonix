#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Start linker_hand_control: register MCP tools and connect to the o6_hand
# primitive through atlas on demand.
set -eo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

export PYTHONPATH="$(rbnx path robonix-api):$PKG_ROOT:${PYTHONPATH:-}"
# In the deployment RBNX_PYTHON points at .venv/bin/python (includes grpcio/mcp).
PY="${RBNX_PYTHON:-python3}"
exec "$PY" -m linker_hand_control.main
