#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Shutdown may trigger arm homing and hand opening; see README.
set -euo pipefail
DEPLOY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RBNX="${RBNX_BIN:-$(command -v rbnx 2>/dev/null || echo "$HOME/.cargo/bin/rbnx")}"
[[ -x "$RBNX" ]] || { echo "rbnx binary not found; set RBNX_BIN" >&2; exit 1; }
cd "$DEPLOY_ROOT"
# Packages shared with other robots are referenced through ${ROBONIX_SOURCE_PATH}.
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$(cd "$DEPLOY_ROOT/../.." && pwd -P)}"
export D1_EDU_URDF="${D1_EDU_URDF_OVERRIDE:-$DEPLOY_ROOT/urdf/robot_right_hand.urdf}"
[[ -f "$D1_EDU_URDF" ]] || { echo 'Missing $D1_EDU_URDF; restore urdf/robot_right_hand.urdf in this directory' >&2; exit 1; }
export D1_ARM_DEVICE="${D1_ARM_DEVICE:-/dev/d1-arm-build-placeholder}"
export D1_HAND_CAN="${D1_HAND_CAN:-build_placeholder}"
export D1_CAMERA_DEVICE="${D1_CAMERA_DEVICE:-/dev/d1-camera-build-placeholder}"
exec "$RBNX" shutdown -f "$DEPLOY_ROOT/robonix_manifest.yaml"
