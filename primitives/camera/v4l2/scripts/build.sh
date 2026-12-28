#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build phase: create the package-owned Python env, install the pinned
# dependencies, run rbnx codegen with that interpreter, then compile-check.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
  echo "[v4l2_camera] clean: removing $BUILD"
  rm -rf "$BUILD"
fi
if ! command -v uv >/dev/null 2>&1; then
  echo "[v4l2_camera] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/getting-started/installation/" >&2
  exit 1
fi

uv venv --allow-existing --python "${CAMERA_PYTHON:-python3}" "$VENV"
ROBONIX_API="$(rbnx path robonix-api)"
uv pip install --python "$VENV/bin/python" --quiet "$ROBONIX_API" -r "$PKG/requirements.txt"

RBNX_CODEGEN_PYTHON="$VENV/bin/python" PATH="$VENV/bin:$PATH" rbnx codegen -p "$PKG"
"$VENV/bin/python" -m compileall -q "$PKG/v4l2_camera"
echo "[v4l2_camera] build done"
