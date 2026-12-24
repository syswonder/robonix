#!/usr/bin/env bash
# Build phase: package venv, Python dependencies, contract stubs, SDK binding.
#
# Layout under rbnx-build/:
#   venv/                         package venv (sees the host ROS 2 install)
#   codegen/proto_gen/            generated gRPC stubs (rbnx codegen)
#   codegen/robonix_mcp_types/    generated MCP types
#   lib/_slamware_sdk*.so         SDK binding, built from native/glue.cpp
#   build.log                     log of the last build
#
# Environment:
#   SLAMWARE_SDK_DIR   vendor SDK directory holding include/ and lib/ (for
#                      example <sdk>/linux-aarch64-release). Download it from
#                      Slamtec and follow its license. Without it the binding
#                      is skipped and only `backend: fake` works.
#   ROBONIX_API_PATH   robonix-api source to install (default: the copy in
#                      the Robonix source tree, `rbnx path robonix-api`)
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
BUILD="rbnx-build"
VENV="$BUILD/venv"
mkdir -p "$BUILD/lib"
exec > >(tee "$BUILD/build.log") 2>&1
echo "[build] $(date -u +%Y-%m-%dT%H:%M:%SZ) $(uname -m) in $PKG"

# 1. venv (uv when available, else the standard library venv)
if [[ ! -x "$VENV/bin/python" ]]; then
    if command -v uv >/dev/null 2>&1; then
        uv venv --system-site-packages "$VENV"
    else
        python3 -m venv --system-site-packages "$VENV"
    fi
fi
PY="$VENV/bin/python"
if command -v uv >/dev/null 2>&1; then
    PIP=(uv pip install --python "$PY")
else
    PIP=("$PY" -m pip install --quiet)
    # A venv that sees system packages would otherwise build robonix-api with
    # the distribution's old setuptools.
    "${PIP[@]}" --upgrade pip "setuptools>=61" wheel
fi
# robonix-api must match the Atlas it registers with: install the copy from
# the local Robonix source tree. The PyPI release predates the shared
# lifecycle Driver that current Atlas requires, so there is no PyPI fallback.
API_SRC="${ROBONIX_API_PATH:-$(rbnx path robonix-api 2>/dev/null || true)}"
if [[ -z "$API_SRC" || ! -f "$API_SRC/pyproject.toml" ]]; then
    echo "[build] error: robonix-api sources not found; set ROBONIX_API_PATH" >&2
    exit 1
fi
# The build writes files next to the sources: install from a private copy.
rm -rf "$BUILD/robonix-api-src"
cp -R "$API_SRC" "$BUILD/robonix-api-src"
echo "[build] robonix-api from $API_SRC"
"${PIP[@]}" "./$BUILD/robonix-api-src[codegen]" "pyyaml>=6" "pybind11>=2.10"

# 2. contract stubs
echo "[build] rbnx codegen"
RBNX_CODEGEN_PYTHON="$PKG/$PY" PATH="$PKG/$VENV/bin:$PATH" rbnx codegen --mcp -p "$PKG"

# 3. SDK binding
if [[ -n "${SLAMWARE_SDK_DIR:-}" ]]; then
    SDK="$SLAMWARE_SDK_DIR"
    [[ -d "$SDK/include/rpos" && -d "$SDK/lib" ]] || { echo "[build] error: $SDK lacks include/rpos or lib" >&2; exit 1; }
    OUT="$BUILD/lib/_slamware_sdk$("$PY" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')"
    echo "[build] compiling SDK binding -> $OUT"
    g++ -O2 -std=c++14 -shared -fPIC -w \
        $("$PY" -m pybind11 --includes) -I"$SDK/include" native/glue.cpp -o "$OUT" \
        -L"$SDK/lib" -Wl,--start-group \
        -lrpos_robotplatforms_rpslamware -lrpos_framework \
        -lboost_atomic -lboost_chrono -lboost_date_time -lboost_regex -lboost_system \
        -lboost_thread -lboost_filesystem -lboost_random \
        -lbase64 -ljsoncpp -lrlelib -lcurl -lssl -lcrypto -lcares -lz \
        -Wl,--end-group -lpthread -ldl -lrt
    PYTHONPATH="$PKG/$BUILD/lib" "$PY" -c "import _slamware_sdk; print('[build] binding ok:', _slamware_sdk.__doc__)"
else
    echo "[build] SLAMWARE_SDK_DIR not set: SDK binding skipped (backend: fake only)"
fi

# 4. import check
PYTHONPATH="$PKG:$PKG/$BUILD/lib:$PKG/$BUILD/codegen/proto_gen:$PKG/$BUILD/codegen/robonix_mcp_types:${PYTHONPATH:-}" \
    "$PY" -c "import robonix_contracts_pb2, robonix_contracts_pb2_grpc, slamware_sdk_chassis.provider"
echo "[build] done"
