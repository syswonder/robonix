#!/usr/bin/env bash
# Start phase: run the provider from the package venv.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
export PYTHONPATH="$PKG:$PKG/rbnx-build/lib:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
exec rbnx-build/venv/bin/python -m slamware_sdk_chassis
