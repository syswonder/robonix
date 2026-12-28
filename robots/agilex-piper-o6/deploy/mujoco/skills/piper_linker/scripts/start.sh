#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# piper_linker skill start - launch the robonix Skill process.
#
# PYTHONPATH must include:
#   - $PKG                        -> lets us import piper_linker.main
#   - rbnx-build/codegen/         -> lets us import codegen-generated proto/MCP code
#   - robonix-api                 -> lets us import robonix_api
#
# Interpreter: robonix_api's MCP interface depends on `mcp` (fastmcp) + grpcio. The
# default python3 on PATH may be a conda env without them, so explicitly pick one that
# has them all; otherwise the skill exits with ModuleNotFoundError when registering its
# first @skill.mcp (boot only reports stage 2 failed).
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

export PYTHONPATH="$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"

if ROBONIX_PY="$(rbnx path robonix-api 2>/dev/null)"; then
    export PYTHONPATH="$ROBONIX_PY:$PYTHONPATH"
fi

_pick_python() {
    for py in "${RBNX_SKILL_PYTHON:-}" \
              "$HOME/mujoco/.venv/bin/python" \
              "$HOME/miniconda3/bin/python3" \
              "$(command -v python3 2>/dev/null || true)"; do
        [[ -n "$py" && -x "$py" ]] || continue
        if "$py" -c 'import mcp, grpc' >/dev/null 2>&1; then
            echo "$py"
            return 0
        fi
    done
    return 1
}

if PY="$(_pick_python)"; then
    exec "$PY" -u -m piper_linker.main
fi

echo "[piper_linker] WARNING: no python3 with mcp+grpcio found - falling back to python3 on PATH" >&2
exec python3 -u -m piper_linker.main
