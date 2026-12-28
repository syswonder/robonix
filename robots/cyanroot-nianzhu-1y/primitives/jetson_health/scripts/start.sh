#!/usr/bin/env bash
# Start the provider from the package virtualenv created by build.sh.
# robonix_api finds the codegen output under rbnx-build/ by itself.
set -eo pipefail
PKG_ROOT="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG_ROOT"

if [[ ! -x .venv/bin/python ]]; then
  echo "[start] error: .venv missing; run scripts/build.sh first" >&2
  exit 1
fi

export PYTHONPATH="$PKG_ROOT:${PYTHONPATH:-}"
exec .venv/bin/python -m jetson_health.main
