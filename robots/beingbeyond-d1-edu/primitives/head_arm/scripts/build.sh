#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build phase: fetch the vendor SDK, create the package-owned Python env,
# install the SDK and the pinned dependencies, run rbnx codegen with that
# interpreter, then compile- and import-check.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
  echo "[d1_arm] clean: removing $BUILD"
  rm -rf "$BUILD"
fi
if ! command -v uv >/dev/null 2>&1; then
  echo "[d1_arm] error: 'uv' not found on PATH. Install: https://docs.astral.sh/uv/getting-started/installation/" >&2
  exit 1
fi
# The SDK ships only as a cp310 aarch64 wheel, so nothing below can work elsewhere.
BASE_PYTHON="${D1_ARM_PYTHON:-python3.10}"
if [[ "$(uname -m)" != "aarch64" ]] || ! "$BASE_PYTHON" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))' 2>/dev/null; then
  echo "[d1_arm] error: the BeingBeyond D1 EDU SDK needs an aarch64 host and Python 3.10. Set D1_ARM_PYTHON to a 3.10 interpreter." >&2
  exit 1
fi
# Hand uv the interpreter that was just checked, not a name it may resolve differently.
BASE_PYTHON="$(command -v "$BASE_PYTHON")"

bash "$PKG/scripts/fetch_sdk.sh"
SDK="$BUILD/sdk"

uv venv --allow-existing --python "$BASE_PYTHON" "$VENV"
ROBONIX_API="$(rbnx path robonix-api)"
# The SDK declares version ranges only; its lock file pins the versions the vendor verified.
uv pip install --python "$VENV/bin/python" --quiet \
  -r "$SDK/requirements-jetson-py310.lock.txt" \
  "$SDK/beingbeyond_d1_edu_sdk-0.2.0-cp310-cp310-linux_aarch64.whl" \
  "$ROBONIX_API" -r "$PKG/requirements.txt"

RBNX_CODEGEN_PYTHON="$VENV/bin/python" PATH="$VENV/bin:$PATH" rbnx codegen -p "$PKG"
"$VENV/bin/python" -m compileall -q "$PKG/d1_arm"
"$VENV/bin/python" -c 'import robonix_api, scipy.spatial.transform; from beingbeyond_d1_edu_sdk import HeadArmRobot; from beingbeyond_d1_edu_sdk.pin_kinematics import D1Kinematics, D1KinematicsConfig; from beingbeyond_d1_edu_sdk.urdf_path import get_default_urdf_path'
echo "[d1_arm] build done"
