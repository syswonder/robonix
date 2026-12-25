#!/usr/bin/env bash
set -euo pipefail
pkg="${RBNX_PACKAGE_ROOT:-$PWD}"
cd "$pkg"
venv="$pkg/rbnx-build/venv"
args=()
codegen=()
deps=()
case "$(basename "$pkg")" in
  chassis_lcm) deps+=(lcm) ;;
  grayscale_service|scene_understanding)
    args+=(--system-site-packages)
    codegen+=(--mcp)
    deps+=("numpy<2" requests)
    ;;
  chassis_control|navigate_to_endpoint) codegen+=(--mcp) ;;
esac
if [[ "${RBNX_BUILD_CLEAN:-}" == 1 ]]; then
    codegen+=(--clean)
fi
rbnx codegen -p "$pkg" "${codegen[@]}"
python3 -m venv "${args[@]}" "$venv"
"$venv/bin/python" -m pip install --disable-pip-version-check "$(rbnx path robonix-api)" "${deps[@]}"
