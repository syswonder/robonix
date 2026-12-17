#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
test -s "$ROOT/robonix_manifest.yaml"
test -s "$ROOT/packages/a2_description/urdf/a2.urdf"
test -s "$ROOT/packages/a2_description/LICENSE.unitree"
test -s "$ROOT/packages/a2_chassis/sdk_daemon/src/main.cpp"
if grep -R -nE '\.(Move|StandUp|StandDown|Damp|BalanceStand|RecoveryStand)\s*\(' "$ROOT/packages/a2_chassis"; then
  echo "Unexpected motion API call in read-only scaffold" >&2; exit 1
fi
echo "A2 scaffold files present; no motion API calls found. No hardware was contacted."
