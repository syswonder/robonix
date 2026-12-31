#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail

case "$#:${1:-}" in
    0:|2:--archive) ;;
    1:--offline) export UV_OFFLINE=1 ;;
    *) echo "Usage: bash setup.sh [--offline | --archive PATH]" >&2; exit 2 ;;
esac

robot="$(cd "$(dirname "$0")" && pwd -P)"
root="$(cd "$robot/../.." && pwd -P)"
cd "$root"
if [[ $(uname -s) != Linux || "$(rbnx path root)" != "$root" ]]; then
    echo "Use Linux and run rbnx setup from this Robonix checkout first." >&2
    exit 1
fi
for idl in common_interfaces/geometry_msgs/msg/Pose rcl_interfaces/builtin_interfaces/msg/Time unique_identifier_msgs/msg/UUID; do
    if [[ ! -f capabilities/lib/$idl.msg ]]; then
        echo "Initialize the three capabilities/lib submodules before building." >&2
        exit 1
    fi
done
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV
NOVA5_PYTHON="$(uv python find --system "${NOVA5_PYTHON:-3.12}")"
export NOVA5_PYTHON
"$NOVA5_PYTHON" -c 'import sys; sys.exit(0 if sys.version_info[:2] == (3, 12) else "Nova5 requires Python 3.12")'
"$NOVA5_PYTHON" "$robot/scripts/fetch_meshes.py" "$@"

# Manifest expansion during a build needs no site settings or model credentials.
export ROBONIX_SOURCE_PATH="$root" NOVA5_CALIBRATION_CONFIG=/dev/null NOVA5_SETTINGS=/dev/null
export NOVA5_GRIPPER_PORT=/dev/null NOVA5_OPERATION_DIR=/dev/null
export VLM_BASE_URL=http://127.0.0.1:50999/v1 VLM_API_KEY=offline VLM_MODEL=offline
rbnx build --no-update-check -f "$robot/robonix_manifest.yaml"
