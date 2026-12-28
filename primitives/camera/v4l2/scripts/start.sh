#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

CODEGEN_ROOT="$PKG_ROOT/rbnx-build/codegen"
export PYTHONPATH="$(rbnx path robonix-api):$PKG_ROOT:$CODEGEN_ROOT/proto_gen:${PYTHONPATH:-}"

PYTHON="$PKG_ROOT/rbnx-build/venv/bin/python"
if [[ ! -x "$PYTHON" ]]; then
  echo "v4l2_camera is not built; run 'rbnx build' first" >&2
  exit 1
fi

exec "$PYTHON" -m v4l2_camera.main
