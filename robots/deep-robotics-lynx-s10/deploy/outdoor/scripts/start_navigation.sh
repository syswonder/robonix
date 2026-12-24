#!/usr/bin/env bash
# Run on the Lynx: start services, load the map automatically, and report navigation readiness without controlling the chassis.
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/environment.sh
# The startup lock is held on fd 9: after exec, only the Python process remains,
# so Ctrl+C / SIGTERM goes straight to it and there is no "only flock killed" half-stopped state.
exec 9>run/boot.lock
flock -n 9 || { echo 'Services are already running (run/boot.lock is held).' >&2; exit 1; }
exec "$LYNX_PYTHON" -u scripts/start_navigation.py
