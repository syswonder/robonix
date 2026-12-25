#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
flags=(--mcp)
if [[ "${RBNX_BUILD_CLEAN:-}" == 1 ]]; then flags+=(--clean); fi
rbnx codegen -p "$PWD" "${flags[@]}"
touch rbnx-build/.rbnx-built
