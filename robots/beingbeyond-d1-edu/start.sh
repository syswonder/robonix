#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Booting runs real provider lifecycles. Review README before use.
set -euo pipefail
DEPLOY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DEPLOY_ROOT"

# An optional .env beside the manifest holds the devices and the chat model.
if [[ -f "$DEPLOY_ROOT/.env" ]]; then
  set -a; source "$DEPLOY_ROOT/.env"; set +a
fi
RBNX="${RBNX_BIN:-$(command -v rbnx 2>/dev/null || echo "$HOME/.cargo/bin/rbnx")}"
[[ -x "$RBNX" ]] || { echo "rbnx binary not found; set RBNX_BIN" >&2; exit 1; }
# Packages shared with other robots are referenced through ${ROBONIX_SOURCE_PATH}.
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$(cd "$DEPLOY_ROOT/../.." && pwd -P)}"
export D1_EDU_URDF="${D1_EDU_URDF_OVERRIDE:-$DEPLOY_ROOT/urdf/robot_right_hand.urdf}"
[[ -f "$D1_EDU_URDF" ]] || { echo 'Missing $D1_EDU_URDF; restore urdf/robot_right_hand.urdf in this directory' >&2; exit 1; }
: "${D1_ARM_DEVICE:?Set D1_ARM_DEVICE to the verified serial device (see .env.example)}"
: "${D1_HAND_CAN:?Set D1_HAND_CAN to the verified hand PCAN interface (see .env.example)}"
: "${D1_CAMERA_DEVICE:?Set D1_CAMERA_DEVICE to the verified stereo camera device (see .env.example)}"
[[ -c "$D1_ARM_DEVICE" && -c "$D1_CAMERA_DEVICE" ]] || {
  echo 'Arm and camera device paths must point to existing character devices' >&2; exit 1;
}

# Read-only hand PCAN-USB detection (vendor:product 0c72:000c). Exactly one
# candidate must match (a set D1_HAND_CAN filters the candidates); it must
# already be UP at 1 Mbit/s in a usable bus state. A DOWN link is NOT
# configured here: the hand primitive brings it up at its own init.
detect_hand_pcan() {
  local iface dev parent details matches=() cand
  for iface in /sys/class/net/*; do
    [[ -e "$iface/device" ]] || continue
    dev="$(readlink -f "$iface/device")"
    parent="$dev"
    while [[ -n "$parent" && "$parent" != "/" ]]; do
      if [[ -r "$parent/idVendor" && -r "$parent/idProduct" ]] \
         && [[ "$(tr 'A-Z' 'a-z' <"$parent/idVendor" 2>/dev/null)" == 0c72 \
            && "$(tr 'A-Z' 'a-z' <"$parent/idProduct" 2>/dev/null)" == 000c ]]; then
        matches+=("${iface##*/}")
        break
      fi
      parent="$(dirname "$parent")"
    done
  done
  if [[ -n "${D1_HAND_CAN:-}" ]]; then
    for cand in "${matches[@]}"; do
      [[ "$cand" == "$D1_HAND_CAN" ]] && { matches=("$cand"); break; }
    done
    [[ "${matches[0]:-}" == "$D1_HAND_CAN" ]] || return 1
  fi
  [[ ${#matches[@]} -eq 1 ]] || return 1
  cand="${matches[0]}"
  details="$(ip -details link show dev "$cand" 2>/dev/null)" || return 1
  grep -q '<[^>]*,UP,' <<<"$details" || return 1
  grep -q 'bitrate 1000000' <<<"$details" || return 1
  grep -qE 'state (ERROR-ACTIVE|ERROR-WARNING|ERROR-PASSIVE)' <<<"$details" || return 1
  echo "$cand"
}

if hand_can="$(detect_hand_pcan)"; then
  export D1_HAND_CAN="$hand_can"
else
  echo "[PCAN] not ready; D1_HAND_CAN=$D1_HAND_CAN is left for the hand primitive to bring up at init" >&2
fi
export D1_ARM_DEVICE D1_CAMERA_DEVICE
: "${VLM_BASE_URL:?Chat is enabled in robonix_manifest.yaml: set VLM_BASE_URL (OpenAI-compatible model address) before starting, e.g. in $DEPLOY_ROOT/.env; see README.md}"
: "${VLM_API_KEY:?Chat is enabled in robonix_manifest.yaml: set VLM_API_KEY before starting, e.g. in $DEPLOY_ROOT/.env; see README.md}"
: "${VLM_MODEL:?Chat is enabled in robonix_manifest.yaml: set VLM_MODEL before starting, e.g. in $DEPLOY_ROOT/.env; see README.md}"
exec "$RBNX" boot -f "$DEPLOY_ROOT/robonix_manifest.yaml" --no-update-check
