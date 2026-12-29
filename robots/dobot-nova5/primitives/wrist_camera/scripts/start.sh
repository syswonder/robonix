#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
root="$(rbnx path root)"
generated="$PWD/rbnx-build/codegen"
export PYTHONPATH="$generated/proto_gen:$generated/robonix_mcp_types:$root/primitives/camera/orbbec"
export ROBONIX_PROVIDER_BIND_HOST=127.0.0.1
export ROBONIX_ADVERTISE_HOST=127.0.0.1
unset PYTHONHOME
exec rbnx-build/venv/bin/python -B -m wrist_rgb.driver
