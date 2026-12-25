#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
export PATH="$HOME/.cargo/bin:$PATH"
for MANIFEST in "$ROOT/robonix_manifest.yaml" "$ROOT/deploy/motion/robonix_manifest.yaml"; do
  STATE="$(dirname "$MANIFEST")/rbnx-boot/state.json"
  if [[ -f "$STATE" ]]; then
    rbnx shutdown -f "$MANIFEST"
  fi
done
