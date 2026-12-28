#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Fetch the collision meshes used by the optional self-collision checker.
# Kinematics, dynamics and joint control only need the lightweight URDF checked
# into models/; meshes are hosted on Robonix Hub and cached by the zip SHA-256.
set -euo pipefail

PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$PKG/rbnx-build"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
ARCHIVE="$CACHE_DIR/qmzs-arm7aix-meshes-v1.zip"
DEST="$BUILD/assets/meshes"
URL="https://hub.robonix.cn/download/robot-assets/robot_mesh/qmzs-arm7aix-meshes/v1/qmzs-arm7aix-meshes-v1.zip"
SHA256="eb28533c5602d05c26327fe4f58f43026770ee3877751bab828eb504cdc05c2f"

log() { echo "[arm7aix/assets] $*"; }
die() { echo "[arm7aix/assets] ERR: $*" >&2; exit 2; }

command -v curl >/dev/null 2>&1 || die "curl is required to download Hub assets"
command -v unzip >/dev/null 2>&1 || die "unzip is required to extract Hub assets"
command -v sha256sum >/dev/null 2>&1 || die "sha256sum is required to verify Hub assets"

mkdir -p "$CACHE_DIR" "$BUILD/assets"

archive_ok() {
    [[ -f "$ARCHIVE" ]] && printf '%s  %s\n' "$SHA256" "$ARCHIVE" | sha256sum -c - >/dev/null 2>&1
}

if ! archive_ok; then
    TMP="$(mktemp "$CACHE_DIR/.qmzs-arm7aix-meshes.XXXXXX")"
    trap 'rm -f "$TMP"' EXIT
    log "downloading qmzs-arm7aix-meshes v1 into $CACHE_DIR"
    curl -fL --retry 3 --connect-timeout 15 -o "$TMP" "$URL" \
        || die "download failed: $URL"
    printf '%s  %s\n' "$SHA256" "$TMP" | sha256sum -c - >/dev/null 2>&1 \
        || die "SHA-256 mismatch for qmzs-arm7aix-meshes-v1.zip"
    mv -f "$TMP" "$ARCHIVE"
    trap - EXIT
fi

if [[ ! -f "$DEST/J1_1.stl" || ! -f "$DEST/c_1.stl" ]]; then
    STAGE="$(mktemp -d "$BUILD/assets/.qmzs-arm7aix-meshes.XXXXXX")"
    trap 'rm -rf "$STAGE"' EXIT
    unzip -q "$ARCHIVE" -d "$STAGE"
    [[ -d "$STAGE/meshes" ]] || die "archive does not contain meshes/"
    rm -rf "$DEST"
    mv "$STAGE/meshes" "$DEST"
    rm -rf "$STAGE"
    trap - EXIT
fi

log "assets ready at $DEST (qmzs-arm7aix-meshes v1, sha256 $SHA256)"
