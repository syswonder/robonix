#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SIM_DIR/../../../../.." && pwd)"
CLOCK_WHEELS="$SIM_DIR/_chronos_wheels"
mkdir -p "$CLOCK_WHEELS"
staging="$(mktemp -d "$CLOCK_WHEELS/.build.XXXXXX")"
trap 'rm -rf -- "$staging"' EXIT
wheel="$(bash "$REPO_ROOT/system/chronos/scripts/build_wheel.sh" "$staging" --compatibility manylinux_2_34)"
rm -f -- "$CLOCK_WHEELS"/robonix_chronos_clock-*.whl
mv -- "$wheel" "$CLOCK_WHEELS/"
