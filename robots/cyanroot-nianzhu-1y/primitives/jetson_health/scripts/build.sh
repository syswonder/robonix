#!/usr/bin/env bash
# Build: create the package virtualenv (.venv), install robonix-api with its
# codegen extra into it, then generate contract stubs with that interpreter.
# robonix-api is installed from a private copy under rbnx-build/ because pip
# writes build metadata next to the sources; the Robonix workspace and the
# system Python are left untouched.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

API_COPY="rbnx-build/robonix-api-src"
rm -rf "$API_COPY"
mkdir -p rbnx-build
cp -R "$(rbnx path robonix-api)" "$API_COPY"

if command -v uv >/dev/null 2>&1; then
  [[ -x .venv/bin/python ]] || uv venv .venv
  uv pip install --python .venv/bin/python "./$API_COPY[codegen]"
else
  [[ -x .venv/bin/python ]] || python3 -m venv .venv
  .venv/bin/python -m pip install "./$API_COPY[codegen]"
fi

FLAGS=(--python "$PKG/.venv/bin/python")
[[ "${RBNX_BUILD_CLEAN:-}" == "1" ]] && FLAGS+=(--clean)
rbnx codegen -p "$PKG" "${FLAGS[@]}"

echo "[build] done."
