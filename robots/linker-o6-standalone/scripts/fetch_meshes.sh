#!/usr/bin/env bash
# Fetch the LinkerHand O6 STL meshes (urdf/meshes) from the Robonix Hub asset
# listed in config/assets.yaml. The zip is cached by its sha256 under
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
  echo "config/assets.yaml is missing url and/or sha256." >&2
  echo "Upload linker-o6-standalone-meshes-v1.zip to Robonix Hub, then fill both fields:" >&2
  echo "  url:    the asset's download URL" >&2
  echo "  sha256: output of 'sha256sum linker-o6-standalone-meshes-v1.zip'" >&2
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
