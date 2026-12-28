#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
rbnx codegen -p "$PWD" --python "${R550_PYTHON:-python3}"
touch rbnx-build/.rbnx-built
