#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

pkill -TERM -f "${PKG}.*human_track.atlas_bridge" 2>/dev/null || true
sleep 1
pkill -KILL -f "${PKG}.*human_track.atlas_bridge" 2>/dev/null || true
