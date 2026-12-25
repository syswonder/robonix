#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"

cd "$PKG"
rbnx validate "$PKG"
rbnx codegen -p "$PKG"
echo "[lynx_chassis] build done"
