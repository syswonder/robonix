#!/usr/bin/env bash
# Run the D1 arm primitive's offline unit tests.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"

resolve_python() {
  local c
  for c in "${D1_ARM_PYTHON:-}" "${BLOCK_GRASP_PYTHON:-}"; do
    if [ -n "$c" ]; then
      [ -x "$c" ] || { echo "[d1_arm] error: pinned Python is not executable: $c" >&2; return 1; }
      echo "$c"; return 0
    fi
  done
  for c in "$PKG/rbnx-build/venv/bin/python" \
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
export PYTHONPATH="${ROBONIX_API}:${PKG}:${PKG}/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}"

exec "$PYTHON" -m unittest discover -s "$PKG/tests" -v
