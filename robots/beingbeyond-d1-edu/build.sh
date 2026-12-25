#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build the whole robot. Every package listed in robonix_manifest.yaml builds
# its own Python environment (see each package's scripts/build.sh); no shared
# environment is created here and no hardware is accessed.
set -euo pipefail
DEPLOY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RBNX="${RBNX_BIN:-$(command -v rbnx 2>/dev/null || echo "$HOME/.cargo/bin/rbnx")}"
[[ -x "$RBNX" ]] || { echo "rbnx binary not found; install rbnx or set RBNX_BIN" >&2; exit 1; }
cd "$DEPLOY_ROOT"

# Packages shared with other robots are referenced through ${ROBONIX_SOURCE_PATH}.
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$(cd "$DEPLOY_ROOT/../.." && pwd -P)}"
export D1_EDU_URDF="${D1_EDU_URDF_OVERRIDE:-$DEPLOY_ROOT/urdf/robot_right_hand.urdf}"
[[ -f "$D1_EDU_URDF" ]] || { echo "Missing $D1_EDU_URDF; restore urdf/robot_right_hand.urdf in this directory" >&2; exit 1; }

# The URDF text is all that parsing, TF and control need. The meshes are only
# rendered in visualization and simulation, so a failed download is a warning.
bash "$DEPLOY_ROOT/urdf/scripts/fetch-assets.sh" || {
  echo "[beingbeyond-d1-edu] WARNING: URDF meshes are not available; visualization and simulation need them, control does not." >&2
}

# Manifest expansion needs values even though build does not access devices.
export D1_ARM_DEVICE="${D1_ARM_DEVICE:-/dev/d1-arm-build-placeholder}"
export D1_HAND_CAN="${D1_HAND_CAN:-build_placeholder}"
export D1_CAMERA_DEVICE="${D1_CAMERA_DEVICE:-/dev/d1-camera-build-placeholder}"
exec "$RBNX" build -f "$DEPLOY_ROOT/robonix_manifest.yaml" --no-update-check
