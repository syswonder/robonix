#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Fetch the BeingBeyond D1 URDF STL meshes and/or the optional YOLO weights
# from Robonix Hub (see config/assets.yaml). Archives are cached under
# ${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip, verified
# before extraction into urdf/meshes/ and models/best.pt.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="$ROOT/config/assets.yaml"
CACHE_DIR="${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}"

log() { echo "[beingbeyond-d1/assets] $*"; }
die() { echo "[beingbeyond-d1/assets] ERR: $*" >&2; exit 2; }

want_meshes=1
want_weights=1
case "${1:-}" in
  "" | --all) ;;
  --meshes) want_weights=0 ;;
  --weights) want_meshes=0 ;;
  *) die "usage: $0 [--meshes|--weights|--all]" ;;
esac

command -v python3 >/dev/null 2>&1 || die "python3 is required"
command -v curl >/dev/null 2>&1 || die "curl is required to download Hub assets"
command -v sha256sum >/dev/null 2>&1 || die "sha256sum is required to verify Hub assets"

# Read one scalar field from a section of config/assets.yaml.
read_field() {
  python3 - "$CONFIG" "$1" "$2" <<'PY'
import sys
from pathlib import Path

cfg_path, section, field = sys.argv[1], sys.argv[2], sys.argv[3]
text = Path(cfg_path).read_text()
value = ""
try:
    import yaml
    data = yaml.safe_load(text) or {}
    value = (data.get(section) or {}).get(field) or ""
except ImportError:
    in_section = False
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        if not raw.startswith((" ", "\t")):
            in_section = line.strip() == f"{section}:"
            continue
        if in_section and ":" in line:
            key, val = line.strip().split(":", 1)
            if key.strip() == field:
                value = val.strip().strip('"').strip("'")
                break
print(value)
PY
}

# Extract matching entries (prefix ending in "/" or exact path) with zip-slip
# protection into the repo root.
extract_archive() {
  python3 - "$1" "$2" "$3" <<'PY'
import sys
import zipfile
from pathlib import Path

archive = Path(sys.argv[1])
dest = Path(sys.argv[2]).resolve()
wanted = sys.argv[3]
written = 0
with zipfile.ZipFile(archive) as zf:
    for info in zf.infolist():
        if info.is_dir():
            continue
        name = info.filename
        if not (name == wanted or (wanted.endswith("/") and name.startswith(wanted))):
            continue
        target = (dest / name).resolve()
        if not target.is_relative_to(dest):
            raise SystemExit(f"zip-slip blocked: {name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        with zf.open(info) as src, open(target, "wb") as dst:
            dst.write(src.read())
        written += 1
if written == 0:
    raise SystemExit(f"archive {archive.name} has no entry matching {wanted}")
PY
}

fetch_asset() {
  local section="$1" wanted="$2" label="$3"
  local url sha archive tmp
  url="$(read_field "$section" url)"
  sha="$(read_field "$section" sha256)"
  [[ -n "$sha" ]] || sha="$(read_field "$section" local_sha256)"
  [[ -n "$url" && -n "$sha" ]] \
    || die "$section in config/assets.yaml has no url/sha256 yet — fill them in after the Hub upload"

  archive="$CACHE_DIR/$sha.zip"
  if [[ ! -f "$archive" ]] || ! printf '%s  %s\n' "$sha" "$archive" | sha256sum -c - >/dev/null 2>&1; then
    tmp="$(mktemp "$CACHE_DIR/.$label.XXXXXX")"
    log "downloading $label into $CACHE_DIR"
    curl -fL --retry 3 --connect-timeout 15 -o "$tmp" "$url" \
      || { rm -f "$tmp"; die "download failed: $url"; }
    printf '%s  %s\n' "$sha" "$tmp" | sha256sum -c - >/dev/null 2>&1 \
      || { rm -f "$tmp"; die "SHA-256 mismatch for $section"; }
    mv -f "$tmp" "$archive"
  fi

  extract_archive "$archive" "$ROOT" "$wanted"
  log "$label ready (${wanted})"
}

mkdir -p "$CACHE_DIR"

if [[ "$want_meshes" -eq 1 ]]; then
  fetch_asset meshes "urdf/meshes/" "beingbeyond-d1-meshes"
fi
if [[ "$want_weights" -eq 1 ]]; then
  fetch_asset yolo_weights "models/best.pt" "beingbeyond-d1-yolo-weights"
fi
