#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Fetch the optional URDF visual/collision meshes from Robonix Hub.
set -euo pipefail

MODEL_DIR="$(cd "$(dirname "$0")/.." && pwd)"
ASSET_DIR="$MODEL_DIR/rbnx-build/assets/urdf"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"

# Immutable public Hub asset: agilex-piper-o6-meshes v1 (robot_mesh).
ASSET_URL="https://hub.robonix.cn/download/robot-assets/robot_mesh/agilex-piper-o6-meshes/v1/agilex-piper-o6-meshes-v1.zip"
ASSET_SHA256="62f4917a1a1009f5d5ad026faa56672b42cc721cb81930a6fe62c5a5038e3af5"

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
  echo "[assets] downloading agilex-piper-o6-meshes v1"
  rm -f "$ARCHIVE"
  curl -fL --silent --show-error --retry 3 --retry-delay 2 --connect-timeout 15 \
    --output "$PARTIAL" "$ASSET_URL"
  verify_sha256 "$PARTIAL" || {
    echo "[assets] SHA-256 mismatch for downloaded URDF mesh asset" >&2
    exit 1
  }
  mv "$PARTIAL" "$ARCHIVE"
else
  echo "[assets] using verified cached URDF mesh bundle"
fi

if [[ ! -f "$ASSET_DIR/.asset-sha256" ]] \
  || [[ "$(cat "$ASSET_DIR/.asset-sha256")" != "$ASSET_SHA256" ]] \
  || [[ ! -f "$ASSET_DIR/meshes/piper/adapter.stl" ]] \
  || [[ ! -f "$ASSET_DIR/meshes/hand/hand_base_link.STL" ]]; then
  mkdir -p "$(dirname "$ASSET_DIR")"
  TMP="$(mktemp -d "$MODEL_DIR/rbnx-build/.urdf-assets.XXXXXX")"
  unzip -q "$ARCHIVE" -d "$TMP"
  printf '%s\n' "$ASSET_SHA256" >"$TMP/.asset-sha256"
  rm -rf "$ASSET_DIR"
  mv "$TMP" "$ASSET_DIR"
  TMP=""
fi
# Keep the assembled model directory self-contained: the tracked URDF uses
# paths relative to this file, so place a copy beside the verified meshes.
cp "$MODEL_DIR/roboarm.urdf" "$ASSET_DIR/roboarm.urdf"
echo "[assets] URDF meshes ready at $ASSET_DIR/meshes"
