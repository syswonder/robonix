#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(dirname "$0")/..}"
root="$(rbnx path root)"
# Generate the read-only arm client from its own IDL without declaring it here.
inputs="$PWD/rbnx-build/wrist-interfaces"
mkdir -p "$inputs"
cp package_manifest.yaml "$inputs/"
ln -sfnT "$root/primitives/arm/dobot_nova/capabilities" "$inputs/capabilities"
exec bash "$root/primitives/_shared/build.sh" camera "$inputs" --mcp
