#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
#
# Standalone build for the ARM7AIX 7-DoF arm primitive package.
#
# The repository root is the primitive package. This script:
#   1. generates the Robonix proto/gRPC stubs and the ROS 2 IDL overlay source,
#   2. builds that overlay with colcon in a ROS 2 environment,
#   3. creates a package-local virtualenv holding robonix-api and the
#      runtime/codegen dependencies from requirements.txt.
#
# Environment overrides:
#   RBNX_PACKAGE_ROOT   package root (default: parent of this script)
#   RBNX_BUILD_CLEAN=1  remove rbnx-build/ before rebuilding
#   RBNX_ROS_SETUP      ROS 2 setup script (default: /opt/ros/humble/setup.bash)
#   ROS_DISTRO          used to pick the default ROS setup script (default: humble)
#   ROBONIX_ASSETS_CACHE  Hub archive cache (default: ~/.cache/robonix/assets)
#
# Python packages are installed with uv. Hosts that cannot reach pypi.org must
# point uv at a reachable index, for example:
#   export UV_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple
# This is deliberately NOT hardcoded: pick the mirror appropriate for the host.
set -euo pipefail

if [[ -n "${RBNX_PACKAGE_ROOT:-}" ]]; then
    PKG="$(cd "$RBNX_PACKAGE_ROOT" && pwd)"
else
    PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fi
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"
ROS_SETUP="${RBNX_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"

log() { echo "[arm7aix/build] $*"; }
die() { echo "[arm7aix/build] ERR: $*" >&2; exit 2; }

cd "$PKG"
[[ -f "$PKG/package_manifest.yaml" ]] || die "$PKG is not a Robonix package (package_manifest.yaml missing)"
command -v rbnx >/dev/null 2>&1 || die "rbnx is required but was not found on PATH"
command -v uv >/dev/null 2>&1 || die "uv is required but was not found on PATH (https://docs.astral.sh/uv/)"
command -v colcon >/dev/null 2>&1 || die "colcon is required but was not found; source ROS 2 or install colcon"
[[ -f "$ROS_SETUP" ]] || die "ROS 2 setup file not found: $ROS_SETUP (set RBNX_ROS_SETUP or ROS_DISTRO)"
[[ -x /usr/bin/python3 ]] || die "/usr/bin/python3 is required"

RBNX_BIN="$(command -v rbnx)"

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    log "clean: removing $BUILD"
    rm -rf -- "$BUILD"
fi
mkdir -p "$BUILD"

# Self-collision meshes are optional at runtime but required to exercise the
# SDK's self-collision checker. Fetch them with the rest of the build inputs.
bash "$PKG/scripts/fetch_assets.sh"

# ROS setup scripts may read unset variables such as AMENT_TRACE_SETUP_FILES.
log "sourcing ROS 2: $ROS_SETUP"
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u

log "rbnx codegen: $RBNX_BIN codegen -p $PKG --ros2"
"$RBNX_BIN" codegen -p "$PKG" --ros2

COLCON_ROOT="$BUILD/codegen/ros2_idl"
[[ -d "$COLCON_ROOT" ]] || die "Robonix ROS 2 IDL workspace was not generated: $COLCON_ROOT"
log "colcon build: $COLCON_ROOT"
(
    cd "$COLCON_ROOT"
    colcon build --packages-up-to arm
)

ROBONIX_API="$("$RBNX_BIN" path robonix-api)"
[[ -d "$ROBONIX_API" ]] || die "robonix-api path not found: $ROBONIX_API"

if [[ ! -x "$VENV/bin/python" ]]; then
    log "creating virtualenv: $VENV"
    uv venv --system-site-packages --python /usr/bin/python3 "$VENV"
fi

log "installing Python dependencies into $VENV"
uv pip install --python "$VENV/bin/python" \
    "$ROBONIX_API" \
    "grpcio-tools>=1.50" \
    -r "$PKG/requirements.txt"

touch "$BUILD/.rbnx-built"
log "done"
