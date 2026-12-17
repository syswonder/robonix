#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 || -z "$1" ]]; then echo "Usage: $0 <network-interface>" >&2; exit 2; fi
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="$HERE/build/a2_state_monitor"
[[ -x "$BIN" ]] || { echo "Build a2_state_monitor first" >&2; exit 2; }
exec "$BIN" "$1"
