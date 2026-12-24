#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
PKG="$(cd "$(dirname "$0")/.." && pwd)"
CHECKOUT="$PKG/rbnx-build/piper_ros"
bash "$PKG/scripts/prepare_piper_ros.sh" "$CHECKOUT" "$PKG/patches/piper_ros.patch"
exec bash "$CHECKOUT/find_all_can_port.sh" "$@"
