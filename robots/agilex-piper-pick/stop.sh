#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
BODY="$(cd "$(dirname "$0")" && pwd)"
exec rbnx shutdown -f "$BODY/robonix_manifest.yaml"
