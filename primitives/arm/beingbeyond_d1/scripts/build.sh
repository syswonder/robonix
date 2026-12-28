#!/usr/bin/env bash
# Build phase: run rbnx codegen so the arm gRPC servicer stubs + message
# classes (arm_pb2, arm_pb2_grpc) are generated under rbnx-build/codegen/,
# then smoke-check that the runtime Python can import the SDK and the stubs.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"

# Runtime Python 3.10 holding beingbeyond_d1_sdk (cp310 wheel) + robonix deps.
# Resolve in order: explicit overrides, package venv, conda env, system 3.10/3.
resolve_python() {
  local c
  for c in "${D1_ARM_PYTHON:-}" "${BLOCK_GRASP_PYTHON:-}"; do
    if [ -n "$c" ]; then
      [ -x "$c" ] || { echo "[d1_arm] error: pinned Python is not executable: $c" >&2; return 1; }
      echo "$c"; return 0
    fi
  done
  for c in "$PKG/rbnx-build/venv/bin/python" \
           "$HOME/miniconda3/envs/bb_d1_robonix/bin/python3"; do
    [ -x "$c" ] && { echo "$c"; return 0; }
  done
  c="$(command -v python3.10 || command -v python3 || true)"
  [ -n "$c" ] && { echo "$c"; return 0; }
  return 1
}
PYTHON="$(resolve_python || true)"
if [ -z "$PYTHON" ]; then
  echo "[d1_arm] error: no Python interpreter found (set D1_ARM_PYTHON)" >&2
  exit 1
fi

if ! "$PYTHON" -c "import beingbeyond_d1_sdk" >/dev/null 2>&1; then
  cat >&2 <<'EOF'
[d1_arm] error: beingbeyond_d1_sdk is not importable from the selected Python.

  beingbeyond_d1_sdk==0.2.0 is a Python 3.10 x86_64 cp310 wheel and is NOT
  committed to this repository:
    beingbeyond_d1_sdk-0.2.0-cp310-cp310-manylinux_2_17_x86_64.manylinux2014_x86_64.whl
  SHA-256: 785f4229147c6225b115bd72cf9521b9d0cf4c0098278c90d1e3b51be69edd5d
  Obtain it from BeingBeyond (legacy repo syswonder/robot-beingbeyond-d1) and install:
    <python3.10> -m pip install <path>/beingbeyond_d1_sdk-0.2.0-cp310-cp310-manylinux_2_17_x86_64.manylinux2014_x86_64.whl

  Then point D1_ARM_PYTHON at that interpreter (or install into the package venv
  rbnx-build/venv or the conda env bb_d1_robonix).
EOF
  exit 1
fi

FLAGS=()
[[ "${RBNX_BUILD_CLEAN:-}" == "1" ]] && FLAGS+=(--clean)
# Do not set RBNX_CODEGEN_PYTHON: let rbnx use its managed codegen toolchain.
rbnx codegen -p "$PKG" "${FLAGS[@]}"

ROBONIX_API="$(rbnx path robonix-api)"
PYTHONPATH="${ROBONIX_API}:${PKG}:${PKG}/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}" \
  "$PYTHON" -c "import beingbeyond_d1_sdk, robonix_api, robonix_api._grpc_server, arm_pb2, robonix_contracts_pb2_grpc, d1_arm.main"
echo "[d1_arm] build done (python=$PYTHON)"
