#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
root="$(rbnx path root)"
# Generate the device clients without publishing either primitive's contracts.
mkdir -p "$PWD/rbnx-build"
inputs="$(mktemp -d "$PWD/rbnx-build/skill-interfaces.XXXXXXXX")"
trap 'rm -r -- "$inputs"' EXIT
cp package_manifest.yaml "$inputs/"
cp -R capabilities "$inputs/"
for pkg in arm/dobot_nova gripper/dh_pgi; do
    cp -R "$root/primitives/$pkg/capabilities/." "$inputs/capabilities/"
done
bash "$root/primitives/_shared/build.sh" skill "$inputs" --mcp
