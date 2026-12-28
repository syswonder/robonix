#!/usr/bin/env bash
# Fetch the JAKA Lumi + TG-9801 URDF STL meshes from the Robonix Hub asset
# library and unpack them into urdf/meshes/.
#
# The meshes are not committed to the main repository. Upload the asset zip
# (kind=robot_mesh, asset_id=jaka-lumi-tg9801-meshes, version=v1,
# robot=jaka-lumi-tg9801, license=Apache-2.0, zip root has asset_manifest.yaml)
# to https://hub.robonix.cn, then fill its public download url and SHA-256 into
# config/assets.yaml. Published versions are immutable: bump the version (v2,
# ...) instead of overwriting. The download is cached under
# ${ROBONIX_ASSETS_CACHE:-~/.cache/robonix/assets}/<sha256>.zip.
#
# Usage: bash robots/jaka-lumi-tg9801/scripts/fetch_meshes.sh
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
CONFIG="$PKG/config/assets.yaml"
TARGET_DIR="$PKG/urdf/meshes"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"

guidance() {
  cat >&2 <<'EOF'
[fetch_meshes] url / sha256 in config/assets.yaml are not filled in yet: the meshes have not been fetched from Robonix Hub.

How to upload and configure the mesh asset:
  1. Open https://hub.robonix.cn and sign in with GitHub (or generate a personal API Key
     on the asset library page and upload directly with curl as described in the guide).
  2. On the asset library, click "Upload asset" and fill in:
       Asset type      robot mesh (robot_mesh)
       Asset ID        jaka-lumi-tg9801-meshes
       Version         v1
       Robot/module    jaka-lumi-tg9801
       License         Apache-2.0
       Resource file   jaka-lumi-tg9801-meshes-v1.zip (zip root contains asset_manifest.yaml)
     Approved versions are immutable; to update, bump the version (e.g. v2) and update
     the version in asset_manifest.yaml accordingly.
  3. After approval, copy the version's public download URL and SHA-256 from the asset
     library page (use the URL shown on that page) and fill them into url and sha256
     in robots/jaka-lumi-tg9801/config/assets.yaml.
  4. Re-run bash robots/jaka-lumi-tg9801/scripts/fetch_meshes.sh: download -> verify SHA-256 -> unpack to
     urdf/meshes/.
EOF
}

read_field() {
  python3 - "$CONFIG" "$1" <<'PY'
import sys

import yaml

with open(sys.argv[1], encoding="utf-8") as handle:
    data = yaml.safe_load(handle) or {}
value = data.get(sys.argv[2])
print("" if value is None else str(value).strip())
PY
}

[[ -f "$CONFIG" ]] || {
  echo "[fetch_meshes] cannot find $CONFIG" >&2
  exit 1
}

URL="$(read_field url)"
SHA256="$(read_field sha256)"

if [[ -z "$URL" || -z "$SHA256" ]]; then
  guidance
  exit 2
fi

SHA256="${SHA256,,}"
if [[ ! "$SHA256" =~ ^[0-9a-f]{64}$ ]]; then
  echo "[fetch_meshes] sha256 in config/assets.yaml is not 64 hex digits: $SHA256" >&2
  exit 1
fi
if [[ ! "$URL" =~ ^https?:// ]]; then
  echo "[fetch_meshes] url in config/assets.yaml is not an http(s) URL: $URL" >&2
  exit 1
fi

for tool in curl unzip sha256sum; do
  command -v "$tool" >/dev/null || {
    echo "[fetch_meshes] missing command: $tool" >&2
    exit 1
  }
done

mkdir -p "$CACHE_DIR"
ARCHIVE="$CACHE_DIR/${SHA256}.zip"

if [[ ! -f "$ARCHIVE" ]]; then
  echo "[fetch_meshes] downloading $URL"
  rm -f "${ARCHIVE}.part"
  curl -fL --retry 3 --retry-delay 2 "$URL" -o "${ARCHIVE}.part"
  echo "${SHA256}  ${ARCHIVE}.part" | sha256sum -c -
  mv "${ARCHIVE}.part" "$ARCHIVE"
else
  echo "[fetch_meshes] using cached $ARCHIVE"
  echo "${SHA256}  ${ARCHIVE}" | sha256sum -c -
fi

# Reject archives with absolute paths or parent-directory components before
# extraction (zip-slip protection).
if unzip -Z1 "$ARCHIVE" | grep -Eq '(^/|(^|/)\.\.(/|$))'; then
  echo "[fetch_meshes] refusing archive with absolute or parent-relative paths" >&2
  exit 1
fi

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT
unzip -q "$ARCHIVE" -d "$TMP_DIR"

if [[ ! -d "$TMP_DIR/urdf/meshes" ]]; then
  echo "[fetch_meshes] asset archive has no urdf/meshes/ (expected layout: asset_manifest.yaml + urdf/meshes/*.stl)" >&2
  exit 1
fi

# Idempotent: remove the old urdf/meshes before unpacking the whole directory, to avoid stale STLs.
rm -rf "$TARGET_DIR"
mkdir -p "$PKG/urdf"
mv "$TMP_DIR/urdf/meshes" "$TARGET_DIR"

COUNT="$(find "$TARGET_DIR" -maxdepth 1 -type f -name '*.stl' | wc -l)"
echo "[fetch_meshes] unpacked $COUNT STL files into $TARGET_DIR"
