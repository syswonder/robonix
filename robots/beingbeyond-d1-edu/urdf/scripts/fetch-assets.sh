#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Fetch the optional URDF visual/collision meshes from Robonix Hub into
# urdf/meshes/, where the tracked urdf/robot_right_hand.urdf references them.
set -euo pipefail

MODEL_DIR="$(cd "$(dirname "$0")/.." && pwd)"
ASSET_DIR="$MODEL_DIR/meshes"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"

# Immutable public Hub asset: beingbeyond-d1-edu-meshes v1 (robot_mesh).
ASSET_URL="https://hub.robonix.cn/download/robot-assets/robot_mesh/beingbeyond-d1-edu-meshes/v1/beingbeyond-d1-edu-meshes-v1.zip"
ASSET_SHA256="115b1707eeeb5097acbbc614cb70e6d3396d1c44edf59ed4e9e1fe8362e126db"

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

if [[ -f "$ASSET_DIR/.asset-sha256" ]] && [[ "$(cat "$ASSET_DIR/.asset-sha256")" == "$ASSET_SHA256" ]] \
   && [[ -f "$ASSET_DIR/right_hand/camera.stl" ]]; then
  echo "[assets] URDF meshes already present at $ASSET_DIR"
  exit 0
fi

command -v curl >/dev/null 2>&1 || { echo "[assets] curl is required to download the meshes" >&2; exit 1; }
command -v unzip >/dev/null 2>&1 || { echo "[assets] unzip is required to extract the meshes" >&2; exit 1; }

mkdir -p "$CACHE_DIR"
if [[ ! -f "$ARCHIVE" ]] || ! verify_sha256 "$ARCHIVE"; then
  echo "[assets] downloading beingbeyond-d1-edu-meshes v1"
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

TMP="$(mktemp -d "$MODEL_DIR/.meshes.XXXXXX")"
unzip -q "$ARCHIVE" 'meshes/*' -d "$TMP"
printf '%s\n' "$ASSET_SHA256" >"$TMP/meshes/.asset-sha256"
rm -rf "$ASSET_DIR"
mv "$TMP/meshes" "$ASSET_DIR"
TMP=""
echo "[assets] URDF meshes ready at $ASSET_DIR"
