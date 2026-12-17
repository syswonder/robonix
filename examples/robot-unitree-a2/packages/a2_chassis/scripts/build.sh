#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SDK="${UNITREE_SDK2_DIR:-}"
if [[ -z "$SDK" || ! -f "$SDK/CMakeLists.txt" ]]; then
  echo "Set UNITREE_SDK2_DIR to a local unitree_sdk2 checkout" >&2; exit 2
fi
cmake -S "$HERE/sdk_daemon" -B "$HERE/build" -DUNITREE_SDK2_DIR="$SDK" -DCMAKE_BUILD_TYPE=Release
cmake --build "$HERE/build" --target a2_state_monitor -j"$(nproc)"
