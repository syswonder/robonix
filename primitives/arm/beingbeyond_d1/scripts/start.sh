#!/usr/bin/env bash
# Start the D1 arm primitive.
#
# Runs on a Python 3.10 env holding the beingbeyond_d1_sdk cp310 wheel +
# numpy/scipy AND robonix_api / grpcio (see README.md).
#
# NOTE: the HeadArm chain (arm + head) shares one serial device (/dev/ttyUSB0).
# Do NOT run this at the same time as the block_grasp skill or any other process
# that opens the same port — they will contend for the serial link.
set -euo pipefail
echo "[d1_arm] starting..."

PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

# Python 3.10 env with the D1 SDK + robonix deps.
resolve_python() {
  local c
  for c in "${D1_ARM_PYTHON:-}" "${BLOCK_GRASP_PYTHON:-}"; do
    if [ -n "$c" ]; then
      [ -x "$c" ] || { echo "[d1_arm] error: pinned Python is not executable: $c" >&2; return 1; }
      echo "$c"; return 0
    fi
  done
  for c in "$PKG_ROOT/rbnx-build/venv/bin/python" \
           "$HOME/miniconda3/envs/bb_d1_robonix/bin/python3"; do
    [ -x "$c" ] && { echo "$c"; return 0; }
  done
  c="$(command -v python3.10 || command -v python3 || true)"
  [ -n "$c" ] && { echo "$c"; return 0; }
  return 1
}
PYTHON="$(resolve_python || true)"
if [ -z "$PYTHON" ]; then
  echo "[d1_arm] error: no Python interpreter found (set D1_ARM_PYTHON)" >&2
  exit 1
fi

ROBONIX_API="$(rbnx path robonix-api)"
export PYTHONPATH="${ROBONIX_API}:${PKG_ROOT}:${PKG_ROOT}/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}"

exec "$PYTHON" -m d1_arm.main
