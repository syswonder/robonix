#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build: package venv under rbnx-build/ (uv), robonix-api into it, then
# generate contract stubs with that interpreter. Dependencies go into this
# venv only, never the system python.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
VENV="rbnx-build/venv"
API_COPY="rbnx-build/robonix-api-src"

for tool in uv rbnx; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "[build] error: '$tool' not found on PATH" >&2
        exit 1
    fi
done
CLEAN=()
if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    rm -rf rbnx-build
    CLEAN=(--clean)
fi
mkdir -p rbnx-build
[[ -x "$VENV/bin/python" ]] || uv venv "$VENV"

# robonix-api must match the Robonix runtime that boots this package, so it
# comes from that installation's source tree, not from an index. A private
# copy keeps pip's build files out of the Robonix tree.
rm -rf "$API_COPY"
cp -R "$(rbnx path robonix-api)" "$API_COPY"
uv pip install --python "$VENV/bin/python" "./$API_COPY[codegen]"

# The provider itself runs from the package root (python -m), so it is not
# installed into the venv.
rbnx codegen -p "$PKG" --python "$PKG/$VENV/bin/python" ${CLEAN[@]+"${CLEAN[@]}"}
echo "[build] done"
