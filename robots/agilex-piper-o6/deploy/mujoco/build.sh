#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Build the deployment through rbnx's own pinned codegen toolchain. Picking a
# host interpreter here can poison RBNX_CODEGEN_PYTHON for child packages.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

bash scripts/fetch-assets.sh

rbnx build "$@"
