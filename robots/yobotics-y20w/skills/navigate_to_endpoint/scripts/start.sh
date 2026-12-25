#!/usr/bin/env bash
set -eo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
exec bash ../../scripts/start_package.sh navigate_to_endpoint.main
