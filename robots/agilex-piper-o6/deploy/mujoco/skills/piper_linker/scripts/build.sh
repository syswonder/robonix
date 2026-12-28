#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# piper_linker skill build - codegen + Python dependencies.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

# -- 1. Codegen: read capabilities/*.toml + lib/**/*.srv,
#       generate Python proto/MCP code under rbnx-build/codegen/ -----------------
if command -v rbnx >/dev/null 2>&1; then
    echo "[build] rbnx codegen --mcp"
    rbnx codegen -p "$PKG" --mcp
else
    echo "[build] WARNING: rbnx not in PATH - skipping codegen"
fi

# -- 2. Python dependencies (this skill uses only stdlib urllib, no third-party deps) --
# Keep the empty pip section to preserve the same build structure as the template.
echo "[build] no third-party deps required (stdlib urllib only)"

echo "[build] done."
