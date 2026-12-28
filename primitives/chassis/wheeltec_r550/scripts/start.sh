#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
source /opt/ros/humble/setup.bash
export ROBONIX_PROVIDER_BIND_HOST="${ROBONIX_PROVIDER_BIND_HOST:-127.0.0.1}"
if [[ -f rbnx-build/ws/install/local_setup.bash ]]; then
    source rbnx-build/ws/install/local_setup.bash
fi
api="$(rbnx path robonix-api)"
export PYTHONPATH="$api:$PWD:$PWD/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}"
exec "${R550_PYTHON:-python3}" -u -m r550_chassis.main
