#!/usr/bin/env bash
set -euo pipefail
pkg="${RBNX_PACKAGE_ROOT:-$PWD}"
cd "$pkg"
venv="$pkg/rbnx-build/venv"
args=()
build_flags=()
codegen=()
deps=()
case "$(basename "$pkg")" in
  chassis_lcm) deps+=(lcm) ;;
  grayscale_service|scene_understanding)
    args+=(--system-site-packages)
    build_flags+=(--no-build-isolation)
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
pip=("$venv/bin/python" -m pip install --disable-pip-version-check)
if (( ${#build_flags[@]} )); then
    # ROS Humble exposes Ubuntu's packaging 21.3. Use local tools for API metadata.
    "${pip[@]}" --upgrade "packaging>=24.0" "setuptools>=61" wheel
fi
"${pip[@]}" "${build_flags[@]}" "$(rbnx path robonix-api)" "${deps[@]}"
