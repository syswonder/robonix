#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Fetch the optional AUBO i10H collision STL meshes from Robonix Hub into
# model/meshes/aubo_i10H/collision/. Control and Soma URDF parsing only need
# model/aubo_i10H_B0.urdf; run this script when 3D mesh rendering is needed.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT/model"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
ARCHIVE="$CACHE_DIR/aubo-i10h-b0-meshes-v1.tar.gz"
URL="https://hub.robonix.cn/download/robot-assets/robot_mesh/aubo-i10h-b0-meshes/v1/aubo-i10h-b0-meshes-v1.tar.gz"
SHA256="e64667b477b8883301878306b1db1e7d8c5c50050e9c18dca77bc94f19f3e77a"

log() { echo "[aubo-i10h-b0/assets] $*"; }
die() { echo "[aubo-i10h-b0/assets] ERR: $*" >&2; exit 2; }

verify_sha256() {
  local file="$1"
  if command -v sha256sum >/dev/null 2>&1; then
    printf '%s  %s\n' "$SHA256" "$file" | sha256sum -c - >/dev/null 2>&1
  elif command -v shasum >/dev/null 2>&1; then
    printf '%s  %s\n' "$SHA256" "$file" | shasum -a 256 -c - >/dev/null 2>&1
  else
    die "sha256sum or shasum is required to verify Hub assets"
  fi
}

command -v curl >/dev/null 2>&1 || die "curl is required to download Hub assets"
command -v tar >/dev/null 2>&1 || die "tar is required to extract Hub assets"

mkdir -p "$CACHE_DIR"

if [[ ! -f "$ARCHIVE" ]] || ! verify_sha256 "$ARCHIVE"; then
  TMP="$(mktemp "$CACHE_DIR/.aubo-i10h-b0-meshes.XXXXXX")"
  trap 'rm -f "$TMP"' EXIT
  log "downloading aubo-i10h-b0-meshes v1 into $CACHE_DIR"
  curl -fL --retry 3 --connect-timeout 15 -o "$TMP" "$URL" \
    || die "download failed: $URL"
  verify_sha256 "$TMP" \
    || die "SHA-256 mismatch for aubo-i10h-b0-meshes-v1.tar.gz"
  mv -f "$TMP" "$ARCHIVE"
  trap - EXIT
fi

STAGE="$(mktemp -d "$DEST/.aubo-i10h-b0-meshes.XXXXXX")"
trap 'rm -rf "$STAGE"' EXIT
tar -xzf "$ARCHIVE" -C "$STAGE"
[[ -f "$STAGE/meshes/aubo_i10H/collision/link0.STL" ]] \
  || die "archive does not contain meshes/aubo_i10H/collision/link0.STL"
rm -rf "$DEST/meshes"
mv "$STAGE/meshes" "$DEST/meshes"
trap - EXIT

log "collision meshes ready at $DEST/meshes/aubo_i10H/collision (aubo-i10h-b0-meshes v1)"
