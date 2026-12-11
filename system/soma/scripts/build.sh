#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "$PKG/../.." && pwd)"
PY="${1:-python3}"
CLOCK_WHEELS="$PKG/rbnx-build/chronos-wheels"

PIP_INSTALL_ARGS=()
if "$PY" -c 'import sys; sys.exit(sys.prefix != sys.base_prefix)'; then
    PIP_INSTALL_ARGS=(--user)
fi

mkdir -p "$CLOCK_WHEELS"
staging="$(mktemp -d "$CLOCK_WHEELS/.build.XXXXXX")"
trap 'rm -rf -- "$staging"' EXIT
wheel="$(bash "$REPO_ROOT/system/chronos/scripts/build_wheel.sh" "$staging" --interpreter "$PY")"

echo "[soma/build] installing Chronos for reader Python: $PY"
"$PY" -m pip install "${PIP_INSTALL_ARGS[@]}" --no-deps --force-reinstall "$wheel"
"$PY" -c "import robonix_chronos_clock"
mv -- "$wheel" "$CLOCK_WHEELS/"
