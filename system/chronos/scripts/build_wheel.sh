#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

CHRONOS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="${1:?wheel output directory required}"
shift
uvx maturin build --release --locked \
    --manifest-path "$CHRONOS_DIR/clock/Cargo.toml" --out "$out" "$@" >&2
shopt -s nullglob
wheels=("$out"/robonix_chronos_clock-*.whl)
if (( ${#wheels[@]} != 1 )); then
    echo "Expected exactly one Chronos wheel in $out" >&2
    exit 1
fi
printf '%s\n' "${wheels[0]}"
