#!/usr/bin/env bash
# Build phase (`rbnx build`): package venv, Python dependencies, and the
# Robonix contract stubs that `rbnx codegen` generates.
#
# Layout under rbnx-build/:
#   venv/               this package's own venv (nothing goes to system python)
#   codegen/proto_gen/  generated stubs, including camera_pb2 for snapshot
#
# Environment:
#   RBNX_BUILD_CLEAN=1   remove rbnx-build/ first
#   UVC_CAMERA_PYTHON    interpreter for the venv (default python3); it must be
#                        the one the host ROS 2 rclpy was built for
#   ROBONIX_API_PATH     robonix-api source to install (default: the copy in
#                        the Robonix source tree, `rbnx path robonix-api`)
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
BUILD="$PKG/rbnx-build"
VENV="$BUILD/venv"

for tool in uv rbnx; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        echo "[build] error: '$tool' not found on PATH" >&2
        exit 1
    fi
done

if [[ "${RBNX_BUILD_CLEAN:-}" == "1" ]]; then
    echo "[build] clean: removing $BUILD"
    rm -rf "$BUILD"
fi

if [[ ! -d "$VENV" ]]; then
    echo "[build] uv venv -> $VENV"
    uv venv --python "${UVC_CAMERA_PYTHON:-python3}" "$VENV"
fi

echo "[build] uv sync (pyproject.toml + uv.lock -> $VENV)"
VIRTUAL_ENV="$VENV" uv sync --active --frozen --no-managed-python

# robonix-api must match the Atlas it registers with. The copy in the local
# Robonix source tree is that version; the PyPI release is only a fallback
# (0.1.0rc1 predates the shared robonix/lifecycle/driver, which current Atlas
# requires). Both carry the same version string, hence --reinstall-package.
API_SRC="${ROBONIX_API_PATH:-$(rbnx path robonix-api 2>/dev/null || true)}"
if [[ -n "$API_SRC" && -f "$API_SRC/pyproject.toml" ]]; then
    echo "[build] robonix-api from $API_SRC"
    uv pip install --python "$VENV/bin/python" --reinstall-package robonix-api \
        "${API_SRC}[codegen]"
else
    echo "[build] warning: no Robonix source tree found; keeping robonix-api from PyPI," \
        "which may not match your Atlas" >&2
fi

echo "[build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$VENV/bin/python" \
    PATH="$VENV/bin:$PATH" \
    rbnx codegen -p "$PKG"

PYTHONPATH="$BUILD/codegen/proto_gen:$PKG" "$VENV/bin/python" - <<'PY'
import camera_pb2
import cv2
import robonix_contracts_pb2_grpc  # noqa: F401
from uvc_camera.node import SNAPSHOT_PB_MODULE

assert SNAPSHOT_PB_MODULE == camera_pb2.__name__
reply = camera_pb2.GetCameraImage_Response()
reply.image.encoding = "rgb8"
print(f"[build] stubs OK (camera_pb2.GetCameraImage_Response); OpenCV {cv2.__version__}")
PY

echo "[build] done."
