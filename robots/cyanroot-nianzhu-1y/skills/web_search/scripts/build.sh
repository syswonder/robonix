#!/usr/bin/env bash
# Build phase: venv, robonix-api and Robonix codegen, all under rbnx-build/.
# Runtime (scripts/start.sh) runs the module from the package root, so this
# package itself needs no install.
#
# Environment:
#   RBNX_BUILD_CLEAN=1   remove rbnx-build/ first
#   ROBONIX_API_PATH     robonix-api source to install (default: the copy in
#                        the Robonix source tree, `rbnx path robonix-api`)
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
VENV="rbnx-build/venv"
API_COPY="rbnx-build/robonix-api-src"

command -v rbnx >/dev/null 2>&1 || { echo "[build] error: rbnx not on PATH" >&2; exit 1; }
[[ "${RBNX_BUILD_CLEAN:-}" == "1" ]] && rm -rf rbnx-build
mkdir -p rbnx-build
[[ -x "$VENV/bin/python" ]] || python3 -m venv "$VENV"
"$VENV/bin/python" -m pip install --upgrade pip >/dev/null

# robonix-api must match the Atlas it registers with: that is the copy in the
# Robonix source tree. The PyPI release (0.1.0rc1) predates the shared
# lifecycle Driver that current Atlas requires, so there is no fallback to it.
API_SRC="${ROBONIX_API_PATH:-$(rbnx path robonix-api 2>/dev/null || true)}"
if [[ -z "$API_SRC" || ! -f "$API_SRC/pyproject.toml" ]]; then
    echo "[build] error: no robonix-api source; set ROBONIX_API_PATH" >&2
    exit 1
fi
# pip writes build files next to the sources it installs: install from a
# private copy so the Robonix source tree stays untouched.
echo "[build] robonix-api from $API_SRC"
rm -rf "$API_COPY" && cp -R "$API_SRC" "$API_COPY"
"$VENV/bin/python" -m pip install --force-reinstall --no-deps "./$API_COPY" >/dev/null
"$VENV/bin/python" -m pip install "./$API_COPY[codegen]"

echo "[build] rbnx codegen"
rbnx codegen -p "$PKG" --mcp --python "$PKG/$VENV/bin/python"

PYTHONPATH="rbnx-build/codegen/proto_gen:rbnx-build/codegen/robonix_mcp_types" \
    "$VENV/bin/python" -c "from web_search_mcp import Search_Request, Search_Response; \
print('[build] stubs OK:', Search_Request.__name__, Search_Response.__name__)"
echo "[build] done"
