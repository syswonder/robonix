#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Fetch the BeingBeyond D1 EDU SDK wheel and its dependency lock file. The SDK
# is vendor software under the MIT license and is not committed to this
# repository. Both files are pinned to one upstream commit and verified by
# SHA-256 before use.
#
# The download goes straight to GitHub. curl honours the standard HTTPS_PROXY /
# https_proxy variables, so set one on a network that reaches GitHub through a
# proxy.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
CACHE="$CACHE_DIR/beingbeyond-d1-edu-sdk"
DEST="$PKG/rbnx-build/sdk"
REPO="BeingBeyond/Beingbeyond_D1_edu_nx"
COMMIT="e6e75b6b67a62aa3fd0ff3f07ba23a5c97fda214"

log() { echo "[d1_hand/sdk] $*"; }
die() { echo "[d1_hand/sdk] ERR: $*" >&2; exit 2; }

command -v curl >/dev/null 2>&1 || die "curl is required to download the SDK"
command -v sha256sum >/dev/null 2>&1 || die "sha256sum is required to verify the SDK"

mkdir -p "$CACHE" "$DEST"

# <path in the upstream commit>|<sha256>
ASSETS=(
  "requirements-jetson-py310.lock.txt|244528ed0dbf91b780f15880d391c41c7463784a08f36e1c2ed175e428ce8bf6"
  "lib/beingbeyond_d1_edu_sdk-0.2.0-cp310-cp310-linux_aarch64.whl|2af417c3386cc6f2aa367130f50119588029355892c05de5bac4d6d4e8adc0aa"
)

for asset in "${ASSETS[@]}"; do
  path="${asset%%|*}"
  sha256="${asset##*|}"
  name="$(basename "$path")"
  cached="$CACHE/$name"
  if ! printf '%s  %s\n' "$sha256" "$cached" | sha256sum -c - >/dev/null 2>&1; then
    log "downloading $path"
    tmp="$(mktemp "$CACHE/.download.XXXXXX")"
    trap 'rm -f "$tmp"' EXIT
    curl -fL --retry 3 --connect-timeout 15 -o "$tmp" "https://raw.githubusercontent.com/$REPO/$COMMIT/$path" \
      || die "download failed: $path"
    printf '%s  %s\n' "$sha256" "$tmp" | sha256sum -c - >/dev/null 2>&1 \
      || die "SHA-256 mismatch for $name"
    mv -f "$tmp" "$cached"
    trap - EXIT
  fi
  cp -f "$cached" "$DEST/$name"
done

log "SDK ready in $DEST (upstream commit $COMMIT)"
