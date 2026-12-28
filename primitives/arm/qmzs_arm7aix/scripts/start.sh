#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Standalone start for the ARM7AIX 7-DoF arm primitive package.
#
# Sources the ROS 2 environment and the generated ROS 2 IDL overlay, then runs
# the primitive module with the package-local virtualenv created by build.sh.
#
# Environment overrides:
#   RBNX_PACKAGE_ROOT   package root (default: parent of this script)
#   RBNX_ROS_SETUP      ROS 2 setup script (default: /opt/ros/humble/setup.bash)
#   ROS_DISTRO          used to pick the default ROS setup script (default: humble)
set -euo pipefail

if [[ -n "${RBNX_PACKAGE_ROOT:-}" ]]; then
    PKG="$(cd "$RBNX_PACKAGE_ROOT" && pwd)"
else
    PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fi
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"
ROS_SETUP="${RBNX_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
ROS2_OVERLAY="$BUILD/codegen/ros2_idl/install/setup.bash"

log() { echo "[arm7aix/start] $*"; }

if [[ ! -x "$VENV/bin/python" ]]; then
    echo "[arm7aix/start] ERR: build environment missing ($VENV/bin/python); run scripts/build.sh first" >&2
    exit 2
fi
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "[arm7aix/start] ERR: ROS 2 setup file not found: $ROS_SETUP" >&2
    exit 2
fi
if [[ ! -f "$ROS2_OVERLAY" ]]; then
    echo "[arm7aix/start] ERR: ROS 2 overlay missing ($ROS2_OVERLAY); run scripts/build.sh first" >&2
    exit 2
fi

# ROS setup scripts may read unset variables such as AMENT_TRACE_SETUP_FILES.
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS2_OVERLAY"
set -u

cd "$PKG"
export ARM7AIX_ASSET_DIR="${ARM7AIX_ASSET_DIR:-$BUILD/assets}"

# Keep the Robonix Python API alongside the package on sys.path so the module
# runs the same way inside and outside a deployment.
if ROBONIX_API="$(rbnx path robonix-api 2>/dev/null)" && [[ -d "$ROBONIX_API" ]]; then
    export PYTHONPATH="$ROBONIX_API:$PKG${PYTHONPATH:+:$PYTHONPATH}"
else
    log "WARN: rbnx path robonix-api unavailable; relying on the virtualenv"
    export PYTHONPATH="$PKG${PYTHONPATH:+:$PYTHONPATH}"
fi
# Codegen outputs are used when present (proto_gen always; MCP types only for
# packages generated with --mcp).
for generated in "$BUILD/codegen/proto_gen" "$BUILD/codegen/robonix_mcp_types"; do
    if [[ -d "$generated" ]]; then
        export PYTHONPATH="$generated:$PYTHONPATH"
    fi
done

exec "$VENV/bin/python" -m arm7aix_controller.main
