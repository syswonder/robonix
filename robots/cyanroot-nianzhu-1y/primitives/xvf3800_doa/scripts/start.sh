#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Start: activate the venv made by build.sh and run the provider.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
export VIRTUAL_ENV="$PKG/rbnx-build/venv"
export PATH="$VIRTUAL_ENV/bin:$PATH"
export PYTHONPATH="$PKG/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}"
exec "$VIRTUAL_ENV/bin/python" -m xvf3800_doa.service
