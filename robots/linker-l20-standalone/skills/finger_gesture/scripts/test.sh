#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# No-hardware tests: pose table, layout validation, dance trajectory, primitive
# adapter and the show_gesture / count_to_five / finger_dance handlers against
# fakes.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

PY="$PKG/rbnx-build/venv/bin/python"
if [[ ! -x "$PY" ]]; then
    PY="${FINGER_GESTURE_PYTHON:-$(command -v python3)}"
fi

if [[ ! -f "$PKG/rbnx-build/codegen/proto_gen/hand_pb2.py" ]]; then
    echo "[finger_gesture/test] generated stubs missing; run bash scripts/build.sh first" >&2
    exit 1
fi

ROBONIX_API="$(rbnx path robonix-api)"
export PYTHONPATH="$ROBONIX_API:$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"

exec "$PY" -m unittest discover -s tests -v
