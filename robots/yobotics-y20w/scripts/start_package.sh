#!/usr/bin/env bash
set -eo pipefail
pkg="${RBNX_PACKAGE_ROOT:-$PWD}"
cd "$pkg"
case "$(basename "$pkg")" in
  grayscale_service|scene_understanding) source /opt/ros/humble/setup.bash ;;
esac
export PYTHONNOUSERSITE=1
export PYTHONPATH="$pkg:$pkg/rbnx-build/codegen/proto_gen:$pkg/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"
exec "$pkg/rbnx-build/venv/bin/python" -u -m "$1"
