#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Fetch the optional URDF visual/collision meshes from Robonix Hub. Control and
# TF publication only need urdf/arm7aix.urdf; this script prepares a complete
# model tree under rbnx-boot/assets/urdf for RViz or other mesh consumers.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT/rbnx-boot/assets/urdf"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
ARCHIVE="$CACHE_DIR/qmzs-arm7aix-meshes-v1.zip"
URL="https://hub.robonix.cn/download/robot-assets/robot_mesh/qmzs-arm7aix-meshes/v1/qmzs-arm7aix-meshes-v1.zip"
SHA256="eb28533c5602d05c26327fe4f58f43026770ee3877751bab828eb504cdc05c2f"

log() { echo "[qmzs-arm7aix/assets] $*"; }
die() { echo "[qmzs-arm7aix/assets] ERR: $*" >&2; exit 2; }

command -v curl >/dev/null 2>&1 || die "curl is required to download Hub assets"
command -v unzip >/dev/null 2>&1 || die "unzip is required to extract Hub assets"
command -v sha256sum >/dev/null 2>&1 || die "sha256sum is required to verify Hub assets"

mkdir -p "$CACHE_DIR" "$ROOT/rbnx-boot/assets"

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

if [[ ! -f "$DEST/meshes/J1_1.stl" || ! -f "$DEST/meshes/c_1.stl" ]]; then
    STAGE="$(mktemp -d "$ROOT/rbnx-boot/assets/.qmzs-arm7aix-meshes.XXXXXX")"
    trap 'rm -rf "$STAGE"' EXIT
    unzip -q "$ARCHIVE" -d "$STAGE"
    [[ -d "$STAGE/meshes" ]] || die "archive does not contain meshes/"
    rm -rf "$DEST"
    mv "$STAGE" "$DEST"
    trap - EXIT
fi
cp -f "$ROOT/urdf/arm7aix.urdf" "$DEST/arm7aix.urdf"
log "mesh-complete model ready at $DEST/arm7aix.urdf (qmzs-arm7aix-meshes v1)"
