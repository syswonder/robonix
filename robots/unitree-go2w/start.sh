#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
set -euo pipefail
exec bash "$(dirname "${BASH_SOURCE[0]}")/deploy/native/start.sh" "$@"
