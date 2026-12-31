#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
export PYTHONPATH="$PWD/rbnx-build/codegen/proto_gen"
unset PYTHONHOME
exec rbnx-build/venv/bin/python -m dobot_nova.driver
