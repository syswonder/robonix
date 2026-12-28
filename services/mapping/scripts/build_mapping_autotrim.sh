#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build the LD_PRELOAD helper used by scripts/start_engine.sh.
#
# scripts/build.sh runs this inside the target image for docker targets and
# on the host for jetson-native, so the shared object always matches the
# target architecture and glibc. The output is a build artifact and is
# gitignored; it is never committed.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
SRC="$PKG/scripts/mapping_autotrim.c"
OUT="${MAPPING_AUTOTRIM_LIB:-$PKG/scripts/libmapping_autotrim.so}"
CC="${MAPPING_AUTOTRIM_CC:-${CC:-gcc}}"

if ! command -v "$CC" >/dev/null 2>&1; then
    echo "[autotrim] ERROR: $CC not found; install gcc in the build environment" >&2
    exit 1
fi

mkdir -p "$(dirname "$OUT")"
echo "[autotrim] $CC -> $OUT"
"$CC" -O2 -Wall -Wextra -fPIC -shared -o "$OUT" "$SRC" -lpthread
