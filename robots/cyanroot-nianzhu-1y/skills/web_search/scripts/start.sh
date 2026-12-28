#!/usr/bin/env bash
# Start phase: serve the skill from the venv prepared by scripts/build.sh.
# The API key comes from the environment (DEEPSEEK_API_KEY by default).
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
CODEGEN="$PKG/rbnx-build/codegen"
export PYTHONPATH="$CODEGEN/proto_gen:$CODEGEN/robonix_mcp_types:${PYTHONPATH:-}"
exec "$PKG/rbnx-build/venv/bin/python" -m web_search_skill.provider
