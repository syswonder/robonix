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
if [[ -n "${2:-}" ]]; then
    mkdir -p "$2/rbnx-build"
    ln -sfnT "$generated" "$2/rbnx-build/codegen"
fi
# The repository runner stores its generator beside the script. Keep that
# cache package-local, including for concurrent builds of other devices.
ln -s "$root/robots/pal-tiago/deploy/webots/scripts/run_python_codegen.sh" "$stage/"
UV_PYTHON="$python" bash "$stage/run_python_codegen.sh" "${2:-$PWD}" \
    --out-dir "$generated" --python "$python" "${@:3}"

# Import the same generated types as start.sh without running the driver.
paths="$generated/proto_gen"
if [[ "$1" == camera || "$1" == skill ]]; then
    paths+=":$generated/robonix_mcp_types"
fi
if [[ "$1" == camera ]]; then
    paths+=":$root/primitives/camera/orbbec"
fi
PYTHONPATH="$paths" "$VENV/bin/python" -B - "$driver" <<'PY'
import importlib
import sys

import robonix_contracts_pb2_grpc
importlib.import_module(f"{sys.argv[1]}.driver")
PY
