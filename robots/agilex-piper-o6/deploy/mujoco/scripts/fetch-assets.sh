#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Fetch the pinned MuJoCo mesh bundle from Robonix Hub into the build tree.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")/.." && pwd)"
SIM_DIR="$DEPLOY_DIR/piper_linker_sim"
ASSET_DIR="$DEPLOY_DIR/rbnx-build/assets/mujoco"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"

# Immutable public Hub asset: agilex-piper-o6-mujoco-scene v1 (sim_scene).
ASSET_URL="https://hub.robonix.cn/download/robot-assets/sim_scene/agilex-piper-o6-mujoco-scene/v1/agilex-piper-o6-mujoco-scene-v1.zip"
ASSET_SHA256="5b18926656589a6cca7ef5af8bcc2bce5ad88975e6675512b08cc47d1cb4e49d"

ARCHIVE="$CACHE_DIR/$ASSET_SHA256.zip"
PARTIAL="$ARCHIVE.part.$$"
TMP=""
cleanup() {
  rm -f "$PARTIAL"
  if [[ -n "$TMP" ]]; then
    rm -rf "$TMP"
  fi
}
trap cleanup EXIT

verify_sha256() {
  printf '%s  %s\n' "$ASSET_SHA256" "$1" | sha256sum -c - >/dev/null 2>&1
}

mkdir -p "$CACHE_DIR"
if [[ ! -f "$ARCHIVE" ]] || ! verify_sha256 "$ARCHIVE"; then
  echo "[assets] downloading agilex-piper-o6-mujoco-scene v1"
  rm -f "$ARCHIVE"
  curl -fL --silent --show-error --retry 3 --retry-delay 2 --connect-timeout 15 \
    --output "$PARTIAL" "$ASSET_URL"
  verify_sha256 "$PARTIAL" || {
    echo "[assets] SHA-256 mismatch for downloaded MuJoCo scene asset" >&2
    exit 1
  }
  mv "$PARTIAL" "$ARCHIVE"
else
  echo "[assets] using verified cached MuJoCo scene bundle"
fi

if [[ ! -f "$ASSET_DIR/.asset-sha256" ]] \
  || [[ "$(cat "$ASSET_DIR/.asset-sha256")" != "$ASSET_SHA256" ]] \
  || [[ ! -f "$ASSET_DIR/piper/link6_trimmed.stl" ]] \
  || [[ ! -f "$ASSET_DIR/linkerhand_o6_right/meshes/hand_base_link.STL" ]]; then
  mkdir -p "$(dirname "$ASSET_DIR")"
  TMP="$(mktemp -d "$DEPLOY_DIR/rbnx-build/.mujoco-assets.XXXXXX")"
  unzip -q "$ARCHIVE" -d "$TMP"
  printf '%s\n' "$ASSET_SHA256" >"$TMP/.asset-sha256"
  rm -rf "$ASSET_DIR"
  mv "$TMP" "$ASSET_DIR"
  TMP=""
fi

# The small editable MJCF XML stays in git and is overlaid on the downloaded
# mesh tree, so runtime and review always use the canonical copy.
cp "$SIM_DIR/scene.xml" "$ASSET_DIR/scene.xml"
cp "$SIM_DIR/piper/piper.xml" "$ASSET_DIR/piper/piper.xml"
cp "$SIM_DIR/linkerhand_o6_right/linkerhand_o6_right.xml" \
  "$ASSET_DIR/linkerhand_o6_right/linkerhand_o6_right.xml"
echo "[assets] MuJoCo model ready at $ASSET_DIR"
