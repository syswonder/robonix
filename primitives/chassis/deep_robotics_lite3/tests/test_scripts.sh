#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
cd "$(dirname "$0")/.."
export RBNX_PACKAGE_ROOT="$PWD"
tools=$(mktemp -d)
cat >"$tools/rbnx" <<'MOCK'
#!/bin/bash
[[ "$*" == "path robonix-api" ]] && echo /example/api
MOCK
cat >"$tools/docker" <<'MOCK'
#!/bin/bash
[[ "$1" == exec && "$*" == *"LITE3_API_PATH=/example/api"* &&
   "$*" == *"LITE3_BACKEND=simulation"* && "$*" == *"ROBONIX_LITE3_MODE=simulation"* &&
   "$*" == *"LITE3_SIM_CONTAINER= "* && "$*" == *"$PWD"* ]]
MOCK
chmod +x "$tools"/{docker,rbnx}
export PATH="$tools" LITE3_SIM_CONTAINER=test ROBONIX_LITE3_MODE=simulation
unset LITE3_BACKEND
/bin/bash scripts/start.sh
if LITE3_BACKEND=hardware /bin/bash scripts/start.sh; then exit 1; fi
