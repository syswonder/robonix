#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Start the finger_gesture skill node (pure consumer of the hand primitive).
set -euo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

PY="$PKG_ROOT/rbnx-build/venv/bin/python"
if [[ ! -x "$PY" ]]; then
    PY="${FINGER_GESTURE_PYTHON:-$(command -v python3)}"
fi

export PYTHONPATH="$(rbnx path robonix-api):$PKG_ROOT:$PKG_ROOT/rbnx-build/codegen/proto_gen:$PKG_ROOT/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"

exec "$PY" -m finger_gesture.main
