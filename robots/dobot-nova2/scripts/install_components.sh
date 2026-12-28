#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export ROBONIX_SOURCE_PATH="${ROBONIX_SOURCE_PATH:-$(git -C "$ROOT" rev-parse --show-toplevel)}"
python3 "$ROOT/scripts/fetch-assets.py"
rbnx build -f "$ROOT/robonix_manifest.yaml" --no-update-check
detector="$ROOT/rbnx-boot/cache/object_detect_for_arm"
uv pip install --python "$detector/rbnx-build/venv/bin/python" \
  -r "$detector/requirements-yolo-onnx.txt"
