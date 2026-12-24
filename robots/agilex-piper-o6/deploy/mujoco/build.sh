#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build the deployment: rbnx build (triggers codegen for the skill + primitive)
#
# Generating Python proto stubs requires grpcio-tools. The default python3 on PATH
# may be a conda environment without grpcio-tools, which makes the build abort with
# "Error: Python module 'grpc_tools' not importable".
# rbnx accepts RBNX_CODEGEN_PYTHON to choose the interpreter (see scripts/build-primitive.sh);
# here we automatically pick one that has grpcio-tools installed.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

_pick_python() {
    for py in "$PWD/.venv/bin/python3" \
              "$HOME/miniconda3/bin/python3" \
              "$(command -v python3 2>/dev/null || true)" \
              /usr/bin/python3; do
        [[ -x "$py" ]] || continue
        if "$py" -c 'import grpc_tools' >/dev/null 2>&1; then
            echo "$py"
            return 0
        fi
    done
    return 1
}

if PY="$(_pick_python)"; then
    export PATH="$(dirname "$PY"):$PATH"      # rbnx uses python3 from PATH to generate the stubs
    export RBNX_CODEGEN_PYTHON="$PY"
    echo "[build] codegen python: $PY"
else
    echo "[build] WARNING: no python3 with grpcio-tools found - proto stubs will not be regenerated" >&2
fi

rbnx build "$@"
