#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
guard="$(cd "$(dirname "$0")" && pwd -P)"
mkdir -p "$PWD/rbnx-build"
stage=$(mktemp -d "$PWD/rbnx-build/dependencies.XXXXXXXX")
trap 'rm -r -- "$stage"' EXIT
bash "$guard/checkout_support.sh" "$stage"
support="$stage/nova5-support"
root="$(rbnx path root)"
case "$1" in
    robot) packages=("$guard" "$support[robot]"); driver=dobot_nova ;;
    pgi) packages=("$guard" "$support[pgi]"); driver=dh_pgi ;;
    camera) packages=("$support" "$PWD/../../python" "$PWD"); driver=wrist_rgb ;;
    skill) packages=("$guard" "$support" "$PWD/../../python" "$PWD[test]"); driver=pick_return ;;
    *) echo "Unsupported dependency selection: $1" >&2; exit 1 ;;
esac
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH
VENV="$PWD/rbnx-build/venv"
uv venv --allow-existing --python "${NOVA5_PYTHON:-3.12}" "$VENV"
python="$VENV/bin/python"
UV_PROJECT_ENVIRONMENT="$VENV" uv sync --project "$root" --frozen \
    --package robonix-api --extra codegen --python "$python"
uv pip install --python "$python" "${packages[@]}" "nova5-support==0.2.0" 'pytest>=7,<10'
uv pip check --python "$python"

generated="$PWD/rbnx-build/codegen"
# Camera and skill contracts are staged separately from their runtime packages.
RBNX_CODEGEN_PYTHON="$python" PATH="$VENV/bin:$PATH" \
    rbnx codegen -p "${2:-$PWD}" --out-dir "$generated" --python "$python" "${@:3}"

# An incremental build can leave MCP files that this driver never loads.
paths="$generated/proto_gen"
mcp_dir=""
if [[ "$1" == camera || "$1" == skill ]]; then
    mcp_dir="$generated/robonix_mcp_types"
    paths+=":$mcp_dir"
fi
if [[ "$1" == camera ]]; then
    paths+=":$root/primitives/camera/orbbec"
fi
PYTHONPATH="$paths" "$VENV/bin/python" -B - "$driver" "$mcp_dir" <<'PY'
import importlib
import sys
from pathlib import Path

import robonix_contracts_pb2_grpc

driver, mcp_dir = sys.argv[1:]
if mcp_dir:
    for module in sorted(Path(mcp_dir).glob("*_mcp.py")):
        importlib.import_module(module.stem)
importlib.import_module(f"{driver}.driver")
PY
