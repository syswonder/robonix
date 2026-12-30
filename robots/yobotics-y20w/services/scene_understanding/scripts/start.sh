#!/usr/bin/env bash
set -eo pipefail
cd "${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
if [[ -f ../../config/dashscope.env ]]; then
    set -a
    source ../../config/dashscope.env
    set +a
fi
exec bash ../../scripts/start_package.sh scene_understanding.main
