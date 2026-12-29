#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
root="$(rbnx path root)"
exec bash "$root/primitives/_shared/build.sh" robot
