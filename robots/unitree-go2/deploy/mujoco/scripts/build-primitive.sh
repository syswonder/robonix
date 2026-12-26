#!/usr/bin/env bash
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/../${1:?package path required}" && pwd)}"
rbnx codegen -p "$PKG" --mcp
