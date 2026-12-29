#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Fetch the LinkerHand L20 right-hand STL meshes (urdf/meshes) from the Robonix
# Hub asset listed in config/assets.yaml. The zip is cached by its sha256 under
# ${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip so repeated
# runs need no network.
set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
robot_dir=$(cd "$script_dir/.." && pwd -P)
config="$robot_dir/config/assets.yaml"

field() {
  awk -v key="$1" '
    $0 ~ "^[[:space:]]*" key ":" {
      sub("^[[:space:]]*" key ":[[:space:]]*", "")
      gsub(/^["\047]|["\047]$/, "")
      print
      exit
    }' "$config"
}

url=$(field url)
sha=$(field sha256 | tr 'A-F' 'a-f')

if [ -z "$url" ] || [ -z "$sha" ]; then
  cat >&2 <<'EOF'
[fetch_meshes] url / sha256 in config/assets.yaml are not filled in yet: the meshes have not been fetched from Robonix Hub.

How to upload and configure the mesh asset:
  1. Open https://hub.robonix.cn and sign in with GitHub (or generate a personal API Key
     on the asset library page and upload directly with curl as described in the guide).
  2. On the asset library, click "Upload asset" and fill in:
       Asset type      robot mesh (robot_mesh)
       Asset ID        linker-l20-standalone-meshes
       Version         v1
       Robot/module    linker-l20-standalone
       License         Apache-2.0
       Resource file   linker-l20-standalone-meshes-v1.zip (zip root contains asset_manifest.yaml)
     Approved versions are immutable; to update, bump the version (e.g. v2) and update
     the version in asset_manifest.yaml accordingly.
  3. After approval, copy the version's public download URL and SHA-256 from the asset
     library page (use the URL shown on that page) and fill them into url and sha256
     in robots/linker-l20-standalone/config/assets.yaml.
  4. Re-run bash scripts/fetch_meshes.sh: download -> verify SHA-256 -> unpack to
     urdf/meshes/.
EOF
  exit 1
fi

verify() {
  local actual
  actual=$(sha256sum "$1" | awk '{print $1}')
  if [ "$actual" != "$sha" ]; then
    echo "sha256 mismatch for $1: expected $sha, got $actual" >&2
    exit 1
  fi
}

cache_dir="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"
mkdir -p "$cache_dir"
cache="$cache_dir/$sha.zip"

if [ -f "$cache" ]; then
  verify "$cache"
else
  tmp="$cache.part"
  trap 'rm -f "$tmp"' EXIT
  curl -fL --retry 3 -o "$tmp" "$url"
  verify "$tmp"
  mv "$tmp" "$cache"
  trap - EXIT
fi

dest="$robot_dir/urdf/meshes"
mkdir -p "$dest"
python3 - "$cache" "$dest" <<'PY'
import pathlib, sys, zipfile

zip_path, dest = sys.argv[1], pathlib.Path(sys.argv[2]).resolve()
prefix = "urdf/meshes/"
with zipfile.ZipFile(zip_path) as zf:
    members = [n for n in zf.namelist() if n.startswith(prefix) and not n.endswith("/")]
    if not members:
        sys.exit(f"no {prefix}* entries in {zip_path}")
    for name in members:
        target = (dest / name[len(prefix):]).resolve()
        if not target.is_relative_to(dest):
            sys.exit(f"unsafe path in zip: {name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(zf.read(name))
print(f"extracted {len(members)} mesh files into {dest}")
PY
