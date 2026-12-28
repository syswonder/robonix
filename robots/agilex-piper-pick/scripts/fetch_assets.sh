#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

BODY="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$BODY/urdf/meshes"
CHECKSUMS="$BODY/urdf/meshes.sha256"
URL=https://hub.robonix.cn/download/robot-assets/robot_mesh/agilex-piper-pick-meshes/v1/agilex-piper-pick-meshes-v1.zip
SHA256=4d1125d6d396443bab558cb04f3448419208dabe2b201123daa824d61c512dfd
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
ARCHIVE="$CACHE_DIR/$SHA256.zip"

mkdir -p "$DEST"
if (cd "$DEST" && sha256sum --check --status "$CHECKSUMS" 2>/dev/null); then
    echo "[piper/assets] verified existing meshes at $DEST"
    exit 0
fi

STAGE="$(mktemp -d "$DEST/.piper-assets.XXXXXX")"
PART="$CACHE_DIR/.$SHA256.$$.part"
trap 'rm -rf -- "$STAGE"; rm -f -- "$PART"' EXIT
mkdir -p "$CACHE_DIR"
if ! echo "$SHA256  $ARCHIVE" | sha256sum --check --status 2>/dev/null; then
    curl -fL --retry 3 "$URL" -o "$STAGE/assets.zip"
    echo "$SHA256  $STAGE/assets.zip" | sha256sum --check --status
    cp "$STAGE/assets.zip" "$PART"
    mv -f -- "$PART" "$ARCHIVE"
fi
unzip -q "$ARCHIVE" -d "$STAGE/unpacked"
(cd "$STAGE/unpacked/meshes" && sha256sum --check "$CHECKSUMS")
while read -r _ mesh; do
    mv -f -- "$STAGE/unpacked/meshes/$mesh" "$DEST/$mesh"
done < "$CHECKSUMS"
echo "[piper/assets] installed verified meshes at $DEST"
