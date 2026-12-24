#!/usr/bin/env bash
# Create the calibration tool's own venv: tools/calibration/.venv
#
# Why a separate venv: the tool runs on the host (not through ROS/robonix) and needs
# host packages such as pyorbbecsdk/opencv; the repo-root .venv is for rbnx codegen
# (numpy 1.23/grpcio pinned) and must not be mixed in.
# Reuse an existing venv; do not delete it.
#
# Python 3.10 is required: jkrc.so in the arm package is a 3.10-built extension; python3
# on PATH may be a different version (a pyenv 3.11 shim on this machine), so resolve a
# 3.10 interpreter explicitly.
set -euo pipefail

TOOL="$(cd "$(dirname "$0")" && pwd)"       # tools/calibration
VENV="${CALIB_VENV:-$TOOL/.venv}"

PY=""
for candidate in /usr/bin/python3.10 "$(command -v python3.10 || true)" "$(command -v python3 || true)"; do
    if [ -n "$candidate" ] && [ -x "$candidate" ] && \
       "$candidate" -c 'import sys; sys.exit(0 if sys.version_info[:2] == (3, 10) else 1)' 2>/dev/null; then
        PY="$candidate"
        break
    fi
done
if [ -z "$PY" ]; then
    echo "error: Python 3.10 not found (jkrc.so is a 3.10 extension; the version cannot be changed)" >&2
    echo "       install one: sudo apt install python3.10 python3.10-venv" >&2
    exit 1
fi
echo "[setup] interpreter: $PY ($("$PY" -V 2>&1))"

if [ -x "$VENV/bin/python" ]; then
    echo "[setup] reusing existing environment → $VENV"
else
    echo "[setup] creating venv → $VENV"
    "$PY" -m venv "$VENV"
fi

echo "[setup] installing dependencies ($TOOL/requirements.txt)"
"$VENV/bin/pip" install -q -r "$TOOL/requirements.txt"

echo "[setup] self-test"
cd "$TOOL"
"$VENV/bin/python" - <<'PY'
import importlib.metadata
import cv2, numpy, scipy, pyorbbecsdk  # noqa: F401
print("[setup]   numpy", numpy.__version__, "| opencv", cv2.__version__,
      "| flask", importlib.metadata.version("flask"))
# Arm package probe + load jkrc through the in-package loader (no hardware touched)
import calib_arm  # noqa: F401
print("[setup]   arm package OK")
PY

echo "[setup] done. See $TOOL/README.md for how to run it"
